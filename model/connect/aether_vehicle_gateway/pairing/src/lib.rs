use argon2::Argon2;
use opaque_ke::{
    rand::rngs::OsRng, CipherSuite, ClientRegistration, ClientRegistrationFinishParameters,
    CredentialFinalization, CredentialRequest, Identifiers, Ristretto255, ServerLogin,
    ServerLoginParameters, ServerRegistration, ServerSetup, TripleDh,
};
use sha2::Sha512;
use std::{panic::catch_unwind, slice};

struct Suite;
impl CipherSuite for Suite {
    type OprfCs = Ristretto255;
    type KeyExchange = TripleDh<Ristretto255, Sha512>;
    type Ksf = Argon2<'static>;
}

#[repr(C)]
#[derive(Clone, Copy)]
pub struct Bytes {
    data: *const u8,
    len: usize,
}

impl Bytes {
    // These buffers are owned by the calling C++ frame.
    unsafe fn read(&self) -> Option<&[u8]> {
        if self.data.is_null() || self.len > 4096 {
            return None;
        }
        Some(slice::from_raw_parts(self.data, self.len))
    }
}

fn identifiers(vehicle: &[u8]) -> Identifiers<'_> {
    Identifiers {
        client: Some(b"zkxs-pair-client-v1"),
        server: Some(vehicle),
    }
}

fn params<'a>(vehicle: &'a [u8], context: &'a [u8]) -> ServerLoginParameters<'a, 'a> {
    ServerLoginParameters {
        context: Some(context),
        identifiers: identifiers(vehicle),
    }
}

fn bundle(first: &[u8], second: &[u8]) -> Vec<u8> {
    let mut bytes = Vec::with_capacity(2 + first.len() + second.len());
    bytes.extend_from_slice(&(first.len() as u16).to_be_bytes());
    bytes.extend_from_slice(first);
    bytes.extend_from_slice(second);
    bytes
}

fn unbundle(bytes: &[u8]) -> Option<(&[u8], &[u8])> {
    let size = u16::from_be_bytes(bytes.get(..2)?.try_into().ok()?) as usize;
    Some((bytes.get(2..2 + size)?, bytes.get(2 + size..)?))
}

unsafe fn send(
    output: *mut u8,
    capacity: usize,
    make: impl FnOnce() -> Option<Vec<u8>> + std::panic::UnwindSafe,
) -> usize {
    let Some(bytes) = catch_unwind(make).ok().flatten() else {
        return 0;
    };
    if output.is_null() || capacity < bytes.len() {
        return 0;
    }
    std::ptr::copy_nonoverlapping(bytes.as_ptr(), output, bytes.len());
    bytes.len()
}

#[no_mangle]
pub unsafe extern "C" fn aether_opaque_register(
    password: Bytes,
    vehicle: Bytes,
    output: *mut u8,
    capacity: usize,
) -> usize {
    send(output, capacity, || {
        let password = password.read()?;
        let vehicle = vehicle.read()?;
        let setup = ServerSetup::<Suite>::new(&mut OsRng);
        let request = ClientRegistration::<Suite>::start(&mut OsRng, password).ok()?;
        let answer = ServerRegistration::start(&setup, request.message, vehicle).ok()?;
        let upload = request.state.finish(
            &mut OsRng,
            password,
            answer.message,
            ClientRegistrationFinishParameters::new(identifiers(vehicle), Some(&Argon2::default())),
        ).ok()?;
        let record = ServerRegistration::finish(upload.message);
        Some(bundle(&setup.serialize(), &record.serialize()))
    })
}

#[no_mangle]
pub unsafe extern "C" fn aether_opaque_start(
    bundle_bytes: Bytes,
    vehicle: Bytes,
    context: Bytes,
    ke1: Bytes,
    output: *mut u8,
    capacity: usize,
) -> usize {
    send(output, capacity, || {
        let (setup, record) = unbundle(bundle_bytes.read()?)?;
        let vehicle = vehicle.read()?;
        let start = ServerLogin::start(
            &mut OsRng,
            &ServerSetup::<Suite>::deserialize(setup).ok()?,
            Some(ServerRegistration::deserialize(record).ok()?),
            CredentialRequest::deserialize(ke1.read()?).ok()?,
            vehicle,
            params(vehicle, context.read()?),
        ).ok()?;
        Some(bundle(&start.state.serialize(), &start.message.serialize()))
    })
}

#[no_mangle]
pub unsafe extern "C" fn aether_opaque_finish(
    state: Bytes,
    vehicle: Bytes,
    context: Bytes,
    ke3: Bytes,
) -> bool {
    catch_unwind(|| {
        ServerLogin::<Suite>::deserialize(state.read()?).ok()?.finish(
            CredentialFinalization::deserialize(ke3.read()?).ok()?,
            params(vehicle.read()?, context.read()?),
        ).ok()
    }).ok().flatten().is_some()
}
