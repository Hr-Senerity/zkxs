param([switch]$ProgramStatus, [switch]$Complete)

$ErrorActionPreference = 'Stop'
if ($ProgramStatus -and $Complete) { throw 'Choose one fixture profile.' }
$pipeName = if ($Complete) { 'aether-p1-complete-control' } elseif ($ProgramStatus) {
    'aether-p1-status-control'
} else { 'aether-p1-7-control' }
$ssh = (Get-Command ssh.exe -CommandType Application).Source
$password = Read-Host 'Jetson P1-7 fixture SSH password' -AsSecureString
$encoding = [Text.UTF8Encoding]::new($false)
$temp = New-Item -ItemType Directory -Path (Join-Path ([IO.Path]::GetTempPath()) ('aether-p17-askpass-' + [Guid]::NewGuid().ToString('N')))
$source = Join-Path $temp.FullName 'Askpass.cs'
$askpass = Join-Path $temp.FullName 'askpass.exe'

function Get-FixtureArguments([hashtable]$Request) {
    switch -CaseSensitive ($Request.command) {
        'snapshot' { return @('snapshot') }
        'status' {
            if (!$ProgramStatus) { throw 'Status controls require the program status fixture.' }
            $arguments = @('status')
            $allowed = @{
                chassis = @('online', 'fault', 'unknown')
                mode = @('auto', 'manual', 'unknown')
                localization = @('slam', 'mapless', 'unknown', 'stale')
            }
            foreach ($field in $allowed.Keys) {
                if ($Request.ContainsKey($field)) {
                    if ($Request[$field] -isnot [string] -or $Request[$field] -cnotin $allowed[$field]) {
                        throw 'Invalid status test input.'
                    }
                    $arguments += @("--$field", $Request[$field])
                }
            }
            if ($arguments.Count -eq 1) { throw 'No status input specified.' }
            return $arguments
        }
        'receipt' {
            $id = [Guid]::Parse([string]$Request.uuid)
            return @('receipt', $id.ToString('D'))
        }
        'goal' {
            $id = [Guid]::Parse([string]$Request.uuid)
            if ($Request.abort -eq $true -and $Request.abort -is [bool] -and !$Request.ContainsKey('remaining')) {
                return @('goal', $id.ToString('N'), '--abort')
            }
            if ($Request.ContainsKey('abort') -or $Request.remaining -isnot [long] -or
                $Request.remaining -lt 1 -or $Request.remaining -gt 64) {
                throw 'Expected an abort or valid remaining count.'
            }
            return @('goal', $id.ToString('N'), '--remaining', [string]$Request.remaining)
        }
        'set' {
            $arguments = @('set')
            $fields = @('remote', 'body', 'state')
            if ($Complete) { $fields += @('path', 'media', 'mode', 'chassis') }
            foreach ($field in $fields) {
                if ($Request.ContainsKey($field)) {
                    $allowed = switch ($field) {
                        'mode' { 'auto'; 'manual'; 'unknown' }
                        'chassis' { 'online'; 'fault'; 'unknown' }
                        default { 'on'; 'off' }
                    }
                    if ($Request[$field] -isnot [string] -or $Request[$field] -cnotin $allowed) {
                        throw 'Expected on or off.'
                    }
                    $arguments += @("--$field", $Request[$field])
                }
            }
            if ($Request.ContainsKey('pulse_ms')) {
                if ($Request.pulse_ms -isnot [long] -or $Request.pulse_ms -lt 100 -or
                    $Request.pulse_ms -gt 2000 -or $Request.remote -cne 'on') {
                    throw 'Invalid remote pulse.'
                }
                $arguments += @('--pulse-ms', [string]$Request.pulse_ms)
            }
            if ($arguments.Count -eq 1) { throw 'No inputs specified.' }
            return $arguments
        }
        default { throw 'Unknown fixture command.' }
    }
}

function Invoke-Fixture([string[]]$Arguments) {
    $command = 'docker exec -w /workspace/aether aether-dev-robot_core-1 python3 -B model/connect/aether_vehicle_gateway/test/track_p1_ops.py'
    if ($ProgramStatus) { $command += ' --program-status' }
    if ($Complete) { $command += ' --complete' }
    $info = [Diagnostics.ProcessStartInfo]::new($ssh)
    $info.UseShellExecute = $false
    $info.CreateNoWindow = $true
    $info.RedirectStandardInput = $true
    $info.RedirectStandardOutput = $true
    $info.RedirectStandardError = $true
    $info.Environment['SSH_ASKPASS'] = $askpass
    $info.Environment['SSH_ASKPASS_REQUIRE'] = 'force'
    $info.Environment['DISPLAY'] = $pipeName
    $info.Environment['AETHER_P17_SSH_PASSWORD'] = [Net.NetworkCredential]::new('', $password).Password
    foreach ($item in @('-T','-o','ConnectTimeout=5','-o','StrictHostKeyChecking=yes',
                        '-o','PreferredAuthentications=password','-o','PubkeyAuthentication=no',
                        '-o','NumberOfPasswordPrompts=1','nvidia@192.168.1.4',
                        ($command + ' ' + ($Arguments -join ' ')))) {
        $info.ArgumentList.Add($item)
    }
    $process = [Diagnostics.Process]::Start($info)
    try {
        $info.Environment.Remove('AETHER_P17_SSH_PASSWORD') | Out-Null
        $process.StandardInput.Close()
        $stdout = $process.StandardOutput.ReadToEndAsync()
        $stderr = $process.StandardError.ReadToEndAsync()
        if (!$process.WaitForExit(10000)) {
            $process.Kill()
            throw 'Fixture SSH timed out.'
        }
        if ($process.ExitCode -ne 0) {
            throw 'The isolated fixture rejected the operation or SSH was unavailable.'
        }
        $decoded = $stdout.GetAwaiter().GetResult() | ConvertFrom-Json -AsHashtable -NoEnumerate
        # Keep zero-, one- and many-row receipt results as JSON arrays.
        return ,$decoded
    } finally {
        $process.Dispose()
    }
}

try {
    [IO.File]::WriteAllText($source, @'
using System;
static class Askpass {
    static void Main() {
        Console.WriteLine(Environment.GetEnvironmentVariable("AETHER_P17_SSH_PASSWORD"));
    }
}
'@, $encoding)
    $compiler = Join-Path $env:WINDIR 'Microsoft.NET\Framework64\v4.0.30319\csc.exe'
    & $compiler /nologo /target:exe "/out:$askpass" $source
    if ($LASTEXITCODE -ne 0) { throw 'Could not compile the temporary SSH responder.' }
    $null = Invoke-Fixture -Arguments @('snapshot')
    Write-Output "READY \\.\pipe\$pipeName"
    $alive = $true
    $lifetime = [Diagnostics.Stopwatch]::StartNew()
    while ($alive -and $lifetime.Elapsed.TotalHours -lt 2) {
        $options = [IO.Pipes.PipeOptions]::CurrentUserOnly -bor [IO.Pipes.PipeOptions]::Asynchronous
        $server = [IO.Pipes.NamedPipeServerStream]::new($pipeName, [IO.Pipes.PipeDirection]::InOut, 1,
                                                     [IO.Pipes.PipeTransmissionMode]::Byte, $options)
        try {
            $wait = $server.WaitForConnectionAsync()
            while (!$wait.Wait(500) -and $lifetime.Elapsed.TotalHours -lt 2) {}
            if (!$server.IsConnected) { break }
            $reader = [IO.StreamReader]::new($server, $encoding, $false, 1024, $true)
            $writer = [IO.StreamWriter]::new($server, $encoding, 1024, $true)
            $writer.AutoFlush = $true
            try {
                $read = $reader.ReadLineAsync()
                if (!$read.Wait(3000) -or !$read.Result -or $read.Result.Length -gt 4096) {
                    throw 'Invalid fixture request.'
                }
                $request = ConvertFrom-Json $read.Result -AsHashtable
                if ($request.command -ceq 'stop') {
                    $alive = $false
                    $reply = @{ok=$true}
                } else {
                    $arguments = Get-FixtureArguments $request
                    $reply = @{ok=$true; result=(Invoke-Fixture -Arguments $arguments)}
                }
            } catch {
                $reply = @{ok=$false; error=$_.Exception.Message}
            }
            try { $writer.WriteLine(($reply | ConvertTo-Json -Depth 20 -Compress)) } catch [IO.IOException] {}
        } finally {
            $server.Dispose()
        }
    }
} finally {
    $password.Dispose()
    foreach ($file in @($source, $askpass)) {
        if (Test-Path -LiteralPath $file) { Remove-Item -LiteralPath $file }
    }
    Remove-Item -LiteralPath $temp.FullName
}
