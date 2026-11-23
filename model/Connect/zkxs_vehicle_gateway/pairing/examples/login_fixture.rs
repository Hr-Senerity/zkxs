//! Drives the native pairing protocol in the gateway integration test.
use argon2::Argon2;
use opaque_ke::{
    rand::rngs::OsRng, CipherSuite, ClientLogin, ClientLoginFinishParameters,
    CredentialResponse, Identifiers, Ristretto255, TripleDh,
};
use sha2::Sha512;
use std::io::{self, BufRead, Write};

struct Suite;
impl CipherSuite for Suite {
    type OprfCs = Ristretto255;
    type KeyExchange = TripleDh<Ristretto255, Sha512>;
    type Ksf = Argon2<'static>;
}

fn decode(value: &str) -> Option<Vec<u8>> {
    value.as_bytes().chunks_exact(2)
        .map(|pair| u8::from_str_radix(std::str::from_utf8(pair).ok()?, 16).ok())
        .collect()
}

fn output(bytes: &[u8]) -> io::Result<()> {
    let mut stdout = io::stdout().lock();
    for value in bytes {
        write!(stdout, "{value:02x}")?;
    }
    writeln!(stdout)?;
    stdout.flush()
}

fn main() -> Result<(), Box<dyn std::error::Error>> {
    let mut lines = io::stdin().lock().lines();
    let mut line = || -> io::Result<String> { lines.next().ok_or(io::ErrorKind::UnexpectedEof)? };
    let password: String = line()?;
    let start = ClientLogin::<Suite>::start(&mut OsRng, password.as_bytes())?;
    output(&start.message.serialize())?;
    let vehicle: String = line()?;
    let terminal: String = line()?;
    let pin: String = line()?;
    let response: String = line()?;
    let mut context = b"zkxs-pair-opaque-v1\0".to_vec();
    context.extend(vehicle.as_bytes());
    context.push(0);
    context.extend(terminal.as_bytes());
    context.push(0);
    context.extend(decode(&pin).ok_or_else(|| io::Error::from(io::ErrorKind::InvalidData))?);
    let message = CredentialResponse::deserialize(
        &decode(&response).ok_or_else(|| io::Error::from(io::ErrorKind::InvalidData))?,
    )?;
    let finished = start.state.finish(
        &mut OsRng,
        password.as_bytes(),
        message,
        ClientLoginFinishParameters {
            context: Some(&context),
            identifiers: Identifiers {
                client: Some(b"zkxs-pair-client-v1"),
                server: Some(vehicle.as_bytes()),
            },
            ksf: Some(&Argon2::default()),
        },
    )?;
    output(&finished.message.serialize())?;
    Ok(())
}
