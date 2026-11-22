param(
    [Parameter(Mandatory)][ValidatePattern('^/tmp/zkxs-p0p1-serve-[a-z0-9-]+$')][string]$FixtureRoot,
    [Parameter(Mandatory)][string]$ExpiresAt,
    [ValidatePattern('^windows-[a-z0-9-]{8,56}$')][string]$TerminalId,
    [string]$Jetson = '192.168.1.4'
)

$ErrorActionPreference = 'Stop'
$deadline = [DateTimeOffset]::Parse($ExpiresAt)
if ($deadline -le [DateTimeOffset]::UtcNow -or $deadline -gt [DateTimeOffset]::UtcNow.AddHours(2)) {
    throw 'The fixture deadline must be within two hours.'
}
$ip = [Net.IPAddress]::Parse($Jetson)
if ($ip.ToString() -notmatch '^192\.168\.[0-9]{1,3}\.[0-9]{1,3}$') {
    throw 'Provide the isolated LAN gateway address.'
}
$ssh = (Get-Command ssh.exe -CommandType Application).Source
$password = Read-Host 'Jetson fixture SSH password' -AsSecureString
$encoding = [Text.UTF8Encoding]::new($false)
$terminal = $TerminalId ?? ('windows-' + [Guid]::NewGuid().ToString())
if (!$terminal) { $terminal = 'windows-' + [Guid]::NewGuid().ToString() }
$pipeName = 'zkxs-2c-' + [Guid]::NewGuid().ToString('N')
$controlPath = Join-Path ([IO.Path]::GetTempPath()) 'zkxs-owner-2c-final-session.json'
$temporary = New-Item -ItemType Directory -Path (Join-Path ([IO.Path]::GetTempPath()) $pipeName)
$askpass = Join-Path $temporary.FullName 'fixture-askpass.exe'
$helper = Join-Path $temporary.FullName 'Askpass.cs'
[IO.File]::WriteAllText($helper, @'
using System;
internal static class Askpass
{
    private static void Main()
    {
        Console.WriteLine(Environment.GetEnvironmentVariable("ZKXS_FIXTURE_SSH_PASSWORD"));
    }
}
'@, $encoding)

try {
    $compiler = Join-Path $env:WINDIR 'Microsoft.NET/Framework64/v4.0.30319/csc.exe'
    & $compiler /nologo /target:exe "/out:$askpass" $helper
    if ($LASTEXITCODE -ne 0) { throw 'Failed to compile ephemeral SSH prompt responder.' }

    function Invoke-FixtureCommand([string]$Command) {
        $processInfo = [Diagnostics.ProcessStartInfo]::new($ssh)
        $processInfo.UseShellExecute = $false
        $processInfo.CreateNoWindow = $true
        $processInfo.RedirectStandardInput = $true
        $processInfo.RedirectStandardOutput = $true
        $processInfo.RedirectStandardError = $true
        $processInfo.Environment['SSH_ASKPASS'] = $askpass
        $processInfo.Environment['SSH_ASKPASS_REQUIRE'] = 'force'
        $processInfo.Environment['DISPLAY'] = 'zkxs-fixture'
        $processInfo.Environment['ZKXS_FIXTURE_SSH_PASSWORD'] = [Net.NetworkCredential]::new('', $password).Password
        foreach ($argument in @('-T','-o','ConnectTimeout=5','-o','StrictHostKeyChecking=yes',
                                '-o','PreferredAuthentications=password','-o','PubkeyAuthentication=no',
                                '-o','NumberOfPasswordPrompts=1',"nvidia@$ip",$Command)) {
            $processInfo.ArgumentList.Add($argument)
        }
        $proc = [Diagnostics.Process]::Start($processInfo)
        try {
            $processInfo.Environment.Remove('ZKXS_FIXTURE_SSH_PASSWORD') | Out-Null
            $proc.StandardInput.Close()
            $stdout = $proc.StandardOutput.ReadToEndAsync()
            $stderr = $proc.StandardError.ReadToEndAsync()
            if (!$proc.WaitForExit(14000)) {
                $proc.Kill()
                throw 'Fixture SSH timed out.'
            }
            if ($proc.ExitCode -ne 0) { throw 'Fixture SSH or the isolated operator rejected the operation.' }
            $stdout.GetAwaiter().GetResult()
        } finally {
            $proc.Dispose()
        }
    }

    $vehicles = @(
        @{slot='a'; vehicle_id='zkxs-p0p1-a'; address="https://${ip}:18470"; port=18470; role='motion_and_archive'},
        @{slot='b'; vehicle_id='zkxs-p0p1-b'; address="https://${ip}:18471"; port=18471; role='motion_and_archive'},
        @{slot='c'; vehicle_id='zkxs-p0p1-c'; address="https://${ip}:18472"; port=18472; role='archive_only'}
    )
    foreach ($vehicle in $vehicles) {
        $fingerprint = (Invoke-FixtureCommand "docker exec zkxs-dev-robot_core-1 cat $FixtureRoot/$($vehicle.slot)/fingerprint").Trim()
        if ($fingerprint -notmatch '^[a-f0-9]{64}$') { throw 'Invalid fixture certificate fingerprint.' }
        $vehicle.fingerprint = $fingerprint
    }
    $description = @{
        ends_at=$deadline.ToUniversalTime().ToString('o'); vehicle_id=$vehicles[0].vehicle_id
        address=$vehicles[0].address; vehicles=$vehicles; target_vehicle=$vehicles[1].vehicle_id
        vehicle_test_binding=@{kind='saved_map';frame_id='map';map_id='sim_airy';version='v1'}
        vehicle_test_goal=@{x_m=1.1;y_m=.2;yaw_rad=.1}
        route=@(@{x_m=0.;y_m=0.;yaw_rad=0.},@{x_m=.6;y_m=.1;yaw_rad=.15},@{x_m=1.1;y_m=.2;yaw_rad=.1})
        source_version=@{map_id='sim_airy';version='v1'}
        initial_pose=@{x_m=.1;y_m=-.1;yaw_rad=.08}
        operator_channel=@{transport='windows_named_pipe'; access='CurrentUserOnly';name=$pipeName;
                           path="\\.\pipe\$pipeName";terminal_id=$terminal;
                           operations=@('pair','controls');control_fields=@('estop','near_obstacle','drive_enabled','path_blocked')}
    }
    $newPath = $controlPath + '.' + $pipeName
    [IO.File]::WriteAllText($newPath, ($description | ConvertTo-Json -Depth 8), $encoding)
    [IO.File]::Move($newPath, $controlPath, $true)
    Write-Output "Published $controlPath"

    while ([DateTimeOffset]::UtcNow -lt $deadline) {
        $server = [IO.Pipes.NamedPipeServerStream]::new($pipeName, [IO.Pipes.PipeDirection]::InOut, 1,
            [IO.Pipes.PipeTransmissionMode]::Byte,
            ([IO.Pipes.PipeOptions]::CurrentUserOnly -bor [IO.Pipes.PipeOptions]::Asynchronous))
        try {
            $wait = $server.WaitForConnectionAsync()
            while (!$wait.Wait(500) -and [DateTimeOffset]::UtcNow -lt $deadline) { }
            if (!$server.IsConnected) { break }
            $reader = [IO.StreamReader]::new($server,$encoding,$false,1024,$true)
            $writer = [IO.StreamWriter]::new($server,$encoding,1024,$true)
            $writer.AutoFlush = $true
            $response = @{ok=$false;error='OPERATION_REJECTED'}
            try {
                $reading = $reader.ReadLineAsync()
                if (!$reading.Wait(3000) -or !$reading.Result -or $reading.Result.Length -gt 4096) {
                    throw 'Invalid operator request.'
                }
                $request = ConvertFrom-Json $reading.Result -AsHashtable
                $key = $request.vehicle_id ?? $vehicles[0].vehicle_id
                $vehicle = $vehicles | Where-Object vehicle_id -eq $key
                if (!$vehicle) { throw 'Unexpected isolated vehicle.' }
                $base = "docker exec -w /workspace/zkxs zkxs-dev-robot_core-1 bash -lc 'source /opt/ros/jazzy/setup.bash && source install/robot_core/setup.bash && source /tmp/zkxs-map-transfer/install/local_setup.bash && python3 model/Connect/zkxs_vehicle_gateway/test/fixture_operator.py --root $FixtureRoot/$($vehicle.slot) --terminal $terminal --host $ip --port $($vehicle.port) --op"
                if ($request.op -eq 'pair') {
                    $result = ConvertFrom-Json (Invoke-FixtureCommand "$base pair'") -AsHashtable
                    if ($result.vehicle_id -ne $key -or $result.terminal_id -ne $terminal -or
                        $result.address -ne $vehicle.address -or $result.tls_fingerprint -ne $vehicle.fingerprint) {
                        throw 'Fixture pair identity mismatch.'
                    }
                } elseif ($request.op -eq 'controls') {
                    $allowed = @{estop='estop'; near_obstacle='block'; drive_enabled='drive'; path_blocked='path'}
                    $result = @{}
                    foreach ($field in $allowed.Keys) {
                        if ($request.ContainsKey($field)) {
                            if ($request[$field] -isnot [bool]) { throw 'Invalid fixture control value.' }
                            $toggle = $request[$field] ? 'on' : 'off'
                            Invoke-FixtureCommand "$base $($allowed[$field])-$toggle'" | Out-Null
                            $result[$field] = $request[$field]
                        }
                    }
                    if (!$result.Count) { throw 'No fixture controls requested.' }
                } else {
                    throw 'Unexpected operation.'
                }
                $response = @{ok=$true;result=$result}
            } catch {
                # Pipe responses never include SSH exceptions or command data.
            }
            $writer.WriteLine(($response | ConvertTo-Json -Depth 6 -Compress))
        } finally {
            $server.Dispose()
        }
    }
} finally {
    $password.Dispose()
    foreach ($path in @($askpass,$helper)) {
        Remove-Item -LiteralPath $path -ErrorAction SilentlyContinue
    }
    Remove-Item -LiteralPath $temporary.FullName -ErrorAction SilentlyContinue
    if (Test-Path -LiteralPath $controlPath) {
        $current = Get-Content -LiteralPath $controlPath -Raw | ConvertFrom-Json
        if ($current.operator_channel.name -eq $pipeName) { Remove-Item -LiteralPath $controlPath }
    }
}
