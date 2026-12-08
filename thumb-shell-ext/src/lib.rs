#![allow(non_snake_case, non_camel_case_types, clippy::missing_safety_doc)]
#![cfg_attr(not(target_os = "windows"), allow(dead_code, unused_imports))]

pub mod mesh_loader;
pub mod raster;

use mesh_loader::ThumbMesh;
use raster::render_thumbnail_bgra_premul;
use std::ffi::c_void;
use std::path::PathBuf;
use std::sync::atomic::{AtomicU32, Ordering};
use std::sync::Mutex;

type HRESULT = i32;
const S_OK: HRESULT = 0;
const S_FALSE: HRESULT = 1;
const E_NOINTERFACE: HRESULT = 0x8000_4002_u32 as i32;
const E_POINTER: HRESULT = 0x8000_4003_u32 as i32;
const E_FAIL: HRESULT = 0x8000_4005_u32 as i32;
const E_OUTOFMEMORY: HRESULT = 0x8007_000E_u32 as i32;
const E_INVALIDARG: HRESULT = 0x8007_0057_u32 as i32;
const CLASS_E_CLASSNOTAVAILABLE: HRESULT = 0x8004_0111_u32 as i32;
const CLASS_E_NOAGGREGATION: HRESULT = 0x8004_0110_u32 as i32;

const WTSAT_ARGB: u32 = 2;
const SIGDN_FILESYSPATH: u32 = 0x8005_8000;
const STATFLAG_DEFAULT: u32 = 0;
const STATFLAG_NONAME: u32 = 1;
const STREAM_SEEK_SET: u32 = 0;

#[repr(C)]
#[derive(Clone, Copy, PartialEq, Eq, Debug)]
pub struct GUID {
    pub data1: u32,
    pub data2: u16,
    pub data3: u16,
    pub data4: [u8; 8],
}

pub const IID_IUNKNOWN: GUID = GUID {
    data1: 0x0000_0000,
    data2: 0x0000,
    data3: 0x0000,
    data4: [0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x46],
};
pub const IID_ICLASSFACTORY: GUID = GUID {
    data1: 0x0000_0001,
    data2: 0x0000,
    data3: 0x0000,
    data4: [0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x46],
};
pub const IID_ITHUMBNAILPROVIDER: GUID = GUID {
    data1: 0xE357_FCCD,
    data2: 0xA995,
    data3: 0x4576,
    data4: [0xB0, 0x1F, 0x23, 0x46, 0x30, 0x15, 0x4E, 0x96],
};
pub const IID_IINITIALIZEWITHSTREAM: GUID = GUID {
    data1: 0xB824_B49D,
    data2: 0x22AC,
    data3: 0x4161,
    data4: [0xAC, 0x8A, 0x99, 0x16, 0xE8, 0xFA, 0x3F, 0x7F],
};
pub const IID_IINITIALIZEWITHFILE: GUID = GUID {
    data1: 0xB7D1_4566,
    data2: 0x0509,
    data3: 0x4CCE,
    data4: [0xA7, 0x1F, 0x0A, 0x55, 0x42, 0x33, 0xBD, 0x9B],
};
pub const IID_IINITIALIZEWITHITEM: GUID = GUID {
    data1: 0x7F73_BE3F,
    data2: 0xFB79,
    data3: 0x493C,
    data4: [0xA6, 0xC7, 0x7E, 0xE1, 0x4E, 0x24, 0x58, 0x41],
};

/// Proveedor por flujo para `.STL` y `.PLY` (corre seguro aislado fuera de proceso en `dllhost.exe`).
pub const CLSID_APEX_STREAM_THUMB: GUID = GUID {
    data1: 0x7A4E_9C10,
    data2: 0x5B2F,
    data3: 0x4D81,
    data4: [0x9E, 0x3A, 0x1C, 0x6F, 0x8B, 0x20, 0x4A, 0x01],
};

/// Proveedor por archivo para `.OBJ` (necesita ruta en disco para resolver `.mtl` y texturas `map_Kd`).
pub const CLSID_APEX_OBJ_THUMB: GUID = GUID {
    data1: 0x7A4E_9C10,
    data2: 0x5B2F,
    data3: 0x4D81,
    data4: [0x9E, 0x3A, 0x1C, 0x6F, 0x8B, 0x20, 0x4A, 0x02],
};

static ACTIVE_OBJECTS: AtomicU32 = AtomicU32::new(0);

#[repr(C)]
struct STATSTG {
    pwcsName: *mut u16,
    type_: u32,
    cbSize: u64,
    mtime: [u32; 2],
    ctime: [u32; 2],
    atime: [u32; 2],
    grfMode: u32,
    grfLocksSupported: u32,
    clsid: GUID,
    grfStateBits: u32,
    reserved: u32,
}

#[repr(C)]
struct BITMAPINFOHEADER {
    biSize: u32,
    biWidth: i32,
    biHeight: i32,
    biPlanes: u16,
    biBitCount: u16,
    biCompression: u32,
    biSizeImage: u32,
    biXPelsPerMeter: i32,
    biYPelsPerMeter: i32,
    biClrUsed: u32,
    biClrImportant: u32,
}

#[cfg(target_os = "windows")]
#[link(name = "gdi32")]
extern "system" {
    fn CreateDIBSection(
        hdc: *mut c_void,
        pbmi: *const BITMAPINFOHEADER,
        usage: u32,
        ppvBits: *mut *mut c_void,
        hSection: *mut c_void,
        offset: u32,
    ) -> *mut c_void;
}

#[cfg(target_os = "windows")]
#[link(name = "ole32")]
extern "system" {
    fn CoTaskMemFree(pv: *mut c_void);
}

#[cfg(not(target_os = "windows"))]
unsafe fn CreateDIBSection(
    _hdc: *mut c_void,
    _pbmi: *const BITMAPINFOHEADER,
    _usage: u32,
    _ppvBits: *mut *mut c_void,
    _hSection: *mut c_void,
    _offset: u32,
) -> *mut c_void {
    std::ptr::null_mut()
}

#[cfg(not(target_os = "windows"))]
unsafe fn CoTaskMemFree(_pv: *mut c_void) {}

#[repr(C)]
struct IStreamVtbl {
    QueryInterface: unsafe extern "system" fn(*mut c_void, *const GUID, *mut *mut c_void) -> HRESULT,
    AddRef: unsafe extern "system" fn(*mut c_void) -> u32,
    Release: unsafe extern "system" fn(*mut c_void) -> u32,
    Read: unsafe extern "system" fn(*mut c_void, *mut c_void, u32, *mut u32) -> HRESULT,
    Write: unsafe extern "system" fn(*mut c_void, *const c_void, u32, *mut u32) -> HRESULT,
    Seek: unsafe extern "system" fn(*mut c_void, i64, u32, *mut u64) -> HRESULT,
    SetSize: unsafe extern "system" fn(*mut c_void, u64) -> HRESULT,
    CopyTo: unsafe extern "system" fn(*mut c_void, *mut c_void, u64, *mut u64, *mut u64) -> HRESULT,
    Commit: unsafe extern "system" fn(*mut c_void, u32) -> HRESULT,
    Revert: unsafe extern "system" fn(*mut c_void) -> HRESULT,
    LockRegion: unsafe extern "system" fn(*mut c_void, u64, u64, u32) -> HRESULT,
    UnlockRegion: unsafe extern "system" fn(*mut c_void, u64, u64, u32) -> HRESULT,
    Stat: unsafe extern "system" fn(*mut c_void, *mut STATSTG, u32) -> HRESULT,
    Clone: unsafe extern "system" fn(*mut c_void, *mut *mut c_void) -> HRESULT,
}

#[repr(C)]
struct ComIStream {
    lpVtbl: *const IStreamVtbl,
}

#[repr(C)]
struct IShellItemVtbl {
    QueryInterface: unsafe extern "system" fn(*mut c_void, *const GUID, *mut *mut c_void) -> HRESULT,
    AddRef: unsafe extern "system" fn(*mut c_void) -> u32,
    Release: unsafe extern "system" fn(*mut c_void) -> u32,
    BindToHandler: unsafe extern "system" fn(*mut c_void, *mut c_void, *const GUID, *const GUID, *mut *mut c_void) -> HRESULT,
    GetParent: unsafe extern "system" fn(*mut c_void, *mut *mut c_void) -> HRESULT,
    GetDisplayName: unsafe extern "system" fn(*mut c_void, u32, *mut *mut u16) -> HRESULT,
    GetAttributes: unsafe extern "system" fn(*mut c_void, u32, *mut u32) -> HRESULT,
    Compare: unsafe extern "system" fn(*mut c_void, *mut c_void, u32, *mut i32) -> HRESULT,
}

#[repr(C)]
struct ComIShellItem {
    lpVtbl: *const IShellItemVtbl,
}

// =========================================================================
// Proveedor COM: IThumbnailProvider + IInitializeWithStream/File/Item
// =========================================================================

#[repr(C)]
struct IThumbnailProviderVtbl {
    QueryInterface: unsafe extern "system" fn(*mut c_void, *const GUID, *mut *mut c_void) -> HRESULT,
    AddRef: unsafe extern "system" fn(*mut c_void) -> u32,
    Release: unsafe extern "system" fn(*mut c_void) -> u32,
    GetThumbnail: unsafe extern "system" fn(*mut c_void, u32, *mut *mut c_void, *mut u32) -> HRESULT,
}

#[repr(C)]
struct IInitializeWithStreamVtbl {
    QueryInterface: unsafe extern "system" fn(*mut c_void, *const GUID, *mut *mut c_void) -> HRESULT,
    AddRef: unsafe extern "system" fn(*mut c_void) -> u32,
    Release: unsafe extern "system" fn(*mut c_void) -> u32,
    Initialize: unsafe extern "system" fn(*mut c_void, *mut c_void, u32) -> HRESULT,
}

#[repr(C)]
struct IInitializeWithFileVtbl {
    QueryInterface: unsafe extern "system" fn(*mut c_void, *const GUID, *mut *mut c_void) -> HRESULT,
    AddRef: unsafe extern "system" fn(*mut c_void) -> u32,
    Release: unsafe extern "system" fn(*mut c_void) -> u32,
    Initialize: unsafe extern "system" fn(*mut c_void, *const u16, u32) -> HRESULT,
}

#[repr(C)]
struct IInitializeWithItemVtbl {
    QueryInterface: unsafe extern "system" fn(*mut c_void, *const GUID, *mut *mut c_void) -> HRESULT,
    AddRef: unsafe extern "system" fn(*mut c_void) -> u32,
    Release: unsafe extern "system" fn(*mut c_void) -> u32,
    Initialize: unsafe extern "system" fn(*mut c_void, *mut c_void, u32) -> HRESULT,
}

enum ThumbSource {
    None,
    FilePath(PathBuf),
    StreamBytes { bytes: Vec<u8>, hint_name: Option<String> },
}

#[repr(C)]
struct ApexThumbProvider {
    vptr_thumb: *const IThumbnailProviderVtbl,
    vptr_stream: *const IInitializeWithStreamVtbl,
    vptr_file: *const IInitializeWithFileVtbl,
    vptr_item: *const IInitializeWithItemVtbl,
    ref_count: AtomicU32,
    allow_stream: bool,
    source: Mutex<ThumbSource>,
}

static THUMB_VTBL: IThumbnailProviderVtbl = IThumbnailProviderVtbl {
    QueryInterface: thumb_qi,
    AddRef: thumb_addref,
    Release: thumb_release,
    GetThumbnail: thumb_get_thumbnail,
};
static STREAM_VTBL: IInitializeWithStreamVtbl = IInitializeWithStreamVtbl {
    QueryInterface: stream_qi,
    AddRef: stream_addref,
    Release: stream_release,
    Initialize: stream_initialize,
};
static FILE_VTBL: IInitializeWithFileVtbl = IInitializeWithFileVtbl {
    QueryInterface: file_qi,
    AddRef: file_addref,
    Release: file_release,
    Initialize: file_initialize,
};
static ITEM_VTBL: IInitializeWithItemVtbl = IInitializeWithItemVtbl {
    QueryInterface: item_qi,
    AddRef: item_addref,
    Release: item_release,
    Initialize: item_initialize,
};

impl ApexThumbProvider {
    fn new(allow_stream: bool) -> *mut Self {
        ACTIVE_OBJECTS.fetch_add(1, Ordering::Relaxed);
        Box::into_raw(Box::new(Self {
            vptr_thumb: &THUMB_VTBL,
            vptr_stream: &STREAM_VTBL,
            vptr_file: &FILE_VTBL,
            vptr_item: &ITEM_VTBL,
            ref_count: AtomicU32::new(1),
            allow_stream,
            source: Mutex::new(ThumbSource::None),
        }))
    }

    unsafe fn qi_impl(&self, riid: *const GUID, ppv: *mut *mut c_void) -> HRESULT {
        if ppv.is_null() {
            return E_POINTER;
        }
        *ppv = std::ptr::null_mut();
        if riid.is_null() {
            return E_INVALIDARG;
        }
        let g = *riid;
        let base = (self as *const Self) as *mut u8;
        let ptr: *mut c_void = if g == IID_IUNKNOWN || g == IID_ITHUMBNAILPROVIDER {
            base as *mut c_void
        } else if g == IID_IINITIALIZEWITHSTREAM && self.allow_stream {
            base.add(std::mem::offset_of!(Self, vptr_stream)) as *mut c_void
        } else if g == IID_IINITIALIZEWITHFILE {
            base.add(std::mem::offset_of!(Self, vptr_file)) as *mut c_void
        } else if g == IID_IINITIALIZEWITHITEM {
            base.add(std::mem::offset_of!(Self, vptr_item)) as *mut c_void
        } else {
            return E_NOINTERFACE;
        };
        self.addref_impl();
        *ppv = ptr;
        S_OK
    }

    fn addref_impl(&self) -> u32 {
        self.ref_count.fetch_add(1, Ordering::Relaxed) + 1
    }

    unsafe fn release_impl(this: *mut Self) -> u32 {
        let prev = (*this).ref_count.fetch_sub(1, Ordering::Release);
        if prev == 1 {
            std::sync::atomic::fence(Ordering::Acquire);
            drop(Box::from_raw(this));
            ACTIVE_OBJECTS.fetch_sub(1, Ordering::Relaxed);
            0
        } else {
            prev - 1
        }
    }
}

unsafe fn from_stream_ptr(p: *mut c_void) -> *mut ApexThumbProvider {
    (p as *mut u8).sub(std::mem::offset_of!(ApexThumbProvider, vptr_stream)) as *mut ApexThumbProvider
}
unsafe fn from_file_ptr(p: *mut c_void) -> *mut ApexThumbProvider {
    (p as *mut u8).sub(std::mem::offset_of!(ApexThumbProvider, vptr_file)) as *mut ApexThumbProvider
}
unsafe fn from_item_ptr(p: *mut c_void) -> *mut ApexThumbProvider {
    (p as *mut u8).sub(std::mem::offset_of!(ApexThumbProvider, vptr_item)) as *mut ApexThumbProvider
}

unsafe extern "system" fn thumb_qi(this: *mut c_void, riid: *const GUID, ppv: *mut *mut c_void) -> HRESULT {
    (*(this as *mut ApexThumbProvider)).qi_impl(riid, ppv)
}
unsafe extern "system" fn thumb_addref(this: *mut c_void) -> u32 {
    (*(this as *mut ApexThumbProvider)).addref_impl()
}
unsafe extern "system" fn thumb_release(this: *mut c_void) -> u32 {
    ApexThumbProvider::release_impl(this as *mut ApexThumbProvider)
}

unsafe extern "system" fn stream_qi(this: *mut c_void, riid: *const GUID, ppv: *mut *mut c_void) -> HRESULT {
    (*from_stream_ptr(this)).qi_impl(riid, ppv)
}
unsafe extern "system" fn stream_addref(this: *mut c_void) -> u32 {
    (*from_stream_ptr(this)).addref_impl()
}
unsafe extern "system" fn stream_release(this: *mut c_void) -> u32 {
    ApexThumbProvider::release_impl(from_stream_ptr(this))
}

unsafe extern "system" fn file_qi(this: *mut c_void, riid: *const GUID, ppv: *mut *mut c_void) -> HRESULT {
    (*from_file_ptr(this)).qi_impl(riid, ppv)
}
unsafe extern "system" fn file_addref(this: *mut c_void) -> u32 {
    (*from_file_ptr(this)).addref_impl()
}
unsafe extern "system" fn file_release(this: *mut c_void) -> u32 {
    ApexThumbProvider::release_impl(from_file_ptr(this))
}

unsafe extern "system" fn item_qi(this: *mut c_void, riid: *const GUID, ppv: *mut *mut c_void) -> HRESULT {
    (*from_item_ptr(this)).qi_impl(riid, ppv)
}
unsafe extern "system" fn item_addref(this: *mut c_void) -> u32 {
    (*from_item_ptr(this)).addref_impl()
}
unsafe extern "system" fn item_release(this: *mut c_void) -> u32 {
    ApexThumbProvider::release_impl(from_item_ptr(this))
}

unsafe fn utf16_ptr_to_string(ptr: *const u16) -> String {
    if ptr.is_null() {
        return String::new();
    }
    let mut len = 0usize;
    while len < 32_768 && *ptr.add(len) != 0 {
        len += 1;
    }
    String::from_utf16_lossy(std::slice::from_raw_parts(ptr, len))
}

unsafe extern "system" fn stream_initialize(
    this: *mut c_void,
    pstream: *mut c_void,
    _grf_mode: u32,
) -> HRESULT {
    if pstream.is_null() {
        return E_INVALIDARG;
    }
    let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let obj = &*from_stream_ptr(this);
        let strm = &*(pstream as *const ComIStream);
        let vtbl = &*strm.lpVtbl;

        // Obtener tamaño y nombre opcional vía Stat()
        let mut stg: STATSTG = std::mem::zeroed();
        let mut hint_name = None;
        let mut cap_hint = 0usize;
        if (vtbl.Stat)(pstream, &mut stg, STATFLAG_DEFAULT) >= 0 {
            cap_hint = (stg.cbSize as usize).min(256 * 1024 * 1024);
            if !stg.pwcsName.is_null() {
                let s = utf16_ptr_to_string(stg.pwcsName);
                CoTaskMemFree(stg.pwcsName as *mut c_void);
                if !s.is_empty() {
                    hint_name = Some(s);
                }
            }
        } else if (vtbl.Stat)(pstream, &mut stg, STATFLAG_NONAME) >= 0 {
            cap_hint = (stg.cbSize as usize).min(256 * 1024 * 1024);
        }

        if cap_hint > 256 * 1024 * 1024 {
            return E_FAIL;
        }
        let mut new_pos = 0u64;
        let _ = (vtbl.Seek)(pstream, 0, STREAM_SEEK_SET, &mut new_pos);

        let mut bytes = Vec::with_capacity(cap_hint.min(8 * 1024 * 1024));
        let mut chunk = [0u8; 65536];
        loop {
            let mut read_n = 0u32;
            let hr = (vtbl.Read)(
                pstream,
                chunk.as_mut_ptr() as *mut c_void,
                chunk.len() as u32,
                &mut read_n,
            );
            if hr < 0 {
                return hr;
            }
            if read_n == 0 {
                break;
            }
            if bytes.len() + (read_n as usize) > 256 * 1024 * 1024 {
                return E_FAIL;
            }
            bytes.extend_from_slice(&chunk[..read_n as usize]);
            if hr == S_FALSE {
                break;
            }
        }
        if bytes.is_empty() {
            return E_FAIL;
        }
        if let Ok(mut guard) = obj.source.lock() {
            *guard = ThumbSource::StreamBytes { bytes, hint_name };
        }
        S_OK
    }));
    res.unwrap_or(E_FAIL)
}

unsafe extern "system" fn file_initialize(
    this: *mut c_void,
    psz_file_path: *const u16,
    _grf_mode: u32,
) -> HRESULT {
    if psz_file_path.is_null() {
        return E_INVALIDARG;
    }
    let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let obj = &*from_file_ptr(this);
        let p = utf16_ptr_to_string(psz_file_path);
        if p.is_empty() {
            return E_INVALIDARG;
        }
        if let Ok(mut guard) = obj.source.lock() {
            *guard = ThumbSource::FilePath(PathBuf::from(p));
        }
        S_OK
    }));
    res.unwrap_or(E_FAIL)
}

unsafe extern "system" fn item_initialize(
    this: *mut c_void,
    psi: *mut c_void,
    grf_mode: u32,
) -> HRESULT {
    if psi.is_null() {
        return E_INVALIDARG;
    }
    let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let obj = &*from_item_ptr(this);
        let si = &*(psi as *const ComIShellItem);
        let vtbl = &*si.lpVtbl;

        let mut path_ptr: *mut u16 = std::ptr::null_mut();
        let hr = (vtbl.GetDisplayName)(psi, SIGDN_FILESYSPATH, &mut path_ptr);
        if hr >= 0 && !path_ptr.is_null() {
            let path_s = utf16_ptr_to_string(path_ptr);
            CoTaskMemFree(path_ptr as *mut c_void);
            if !path_s.is_empty() {
                if let Ok(mut guard) = obj.source.lock() {
                    *guard = ThumbSource::FilePath(PathBuf::from(path_s));
                }
                return S_OK;
            }
        }

        // Respaldo: si el ítem no tiene ruta física directa, intentar BindToHandler(BHID_Stream)
        {
            const BHID_STREAM: GUID = GUID {
                data1: 0x1CEB_B3AB,
                data2: 0x7C10,
                data3: 0x499A,
                data4: [0xA4, 0x17, 0x92, 0xCA, 0x16, 0xC4, 0xCB, 0x83],
            };
            const IID_ISTREAM: GUID = GUID {
                data1: 0x0000_000C,
                data2: 0x0000,
                data3: 0x0000,
                data4: [0xC0, 0x00, 0x00, 0x00, 0x00, 0x00, 0x00, 0x46],
            };
            let mut strm_ptr: *mut c_void = std::ptr::null_mut();
            let hr_b = (vtbl.BindToHandler)(
                psi,
                std::ptr::null_mut(),
                &BHID_STREAM,
                &IID_ISTREAM,
                &mut strm_ptr,
            );
            if hr_b >= 0 && !strm_ptr.is_null() {
                let s_this = (from_item_ptr(this) as *mut u8)
                    .add(std::mem::offset_of!(ApexThumbProvider, vptr_stream))
                    as *mut c_void;
                let init_hr = stream_initialize(s_this, strm_ptr, grf_mode);
                let strm = &*(strm_ptr as *const ComIStream);
                ((*strm.lpVtbl).Release)(strm_ptr);
                return init_hr;
            }
        }
        E_FAIL
    }));
    res.unwrap_or(E_FAIL)
}

unsafe extern "system" fn thumb_get_thumbnail(
    this: *mut c_void,
    cx: u32,
    phbmp: *mut *mut c_void,
    pdw_alpha: *mut u32,
) -> HRESULT {
    if phbmp.is_null() || pdw_alpha.is_null() {
        return E_POINTER;
    }
    *phbmp = std::ptr::null_mut();
    *pdw_alpha = 0;

    let res = std::panic::catch_unwind(std::panic::AssertUnwindSafe(|| {
        let obj = &*(this as *mut ApexThumbProvider);
        let mesh = {
            let Ok(guard) = obj.source.lock() else {
                return E_FAIL;
            };
            match &*guard {
                ThumbSource::None => return E_FAIL,
                ThumbSource::FilePath(p) => match ThumbMesh::load_from_path(p) {
                    Ok(m) => m,
                    Err(_) => return E_FAIL,
                },
                ThumbSource::StreamBytes { bytes, hint_name } => {
                    match ThumbMesh::load_from_bytes(bytes, hint_name.as_deref(), None) {
                        Ok(m) => m,
                        Err(_) => return E_FAIL,
                    }
                }
            }
        };
        if mesh.is_empty() {
            return E_FAIL;
        }

        let sz = cx.clamp(16, 512);
        let bgra = render_thumbnail_bgra_premul(&mesh, sz);
        if bgra.len() != (sz as usize) * (sz as usize) * 4 {
            return E_FAIL;
        }

        let bmi = BITMAPINFOHEADER {
            biSize: std::mem::size_of::<BITMAPINFOHEADER>() as u32,
            biWidth: sz as i32,
            biHeight: -(sz as i32), // top-down DIB coincidiendo exactamente con bgra
            biPlanes: 1,
            biBitCount: 32,
            biCompression: 0, // BI_RGB
            biSizeImage: bgra.len() as u32,
            biXPelsPerMeter: 0,
            biYPelsPerMeter: 0,
            biClrUsed: 0,
            biClrImportant: 0,
        };
        let mut bits: *mut c_void = std::ptr::null_mut();
        let hbmp = CreateDIBSection(
            std::ptr::null_mut(),
            &bmi,
            0, // DIB_RGB_COLORS
            &mut bits,
            std::ptr::null_mut(),
            0,
        );
        if hbmp.is_null() || bits.is_null() {
            return E_OUTOFMEMORY;
        }
        std::ptr::copy_nonoverlapping(bgra.as_ptr(), bits as *mut u8, bgra.len());
        *phbmp = hbmp;
        *pdw_alpha = WTSAT_ARGB;
        S_OK
    }));
    res.unwrap_or(E_FAIL)
}

// =========================================================================
// IClassFactory + Exports DLL Estándar (DllGetClassObject / DllCanUnloadNow)
// =========================================================================

#[repr(C)]
struct IClassFactoryVtbl {
    QueryInterface: unsafe extern "system" fn(*mut c_void, *const GUID, *mut *mut c_void) -> HRESULT,
    AddRef: unsafe extern "system" fn(*mut c_void) -> u32,
    Release: unsafe extern "system" fn(*mut c_void) -> u32,
    CreateInstance: unsafe extern "system" fn(*mut c_void, *mut c_void, *const GUID, *mut *mut c_void) -> HRESULT,
    LockServer: unsafe extern "system" fn(*mut c_void, i32) -> HRESULT,
}

#[repr(C)]
struct ApexClassFactory {
    vptr: *const IClassFactoryVtbl,
    ref_count: AtomicU32,
    allow_stream: bool,
}

static CLASS_FACTORY_VTBL: IClassFactoryVtbl = IClassFactoryVtbl {
    QueryInterface: cf_qi,
    AddRef: cf_addref,
    Release: cf_release,
    CreateInstance: cf_create_instance,
    LockServer: cf_lock_server,
};

impl ApexClassFactory {
    fn new(allow_stream: bool) -> *mut Self {
        ACTIVE_OBJECTS.fetch_add(1, Ordering::Relaxed);
        Box::into_raw(Box::new(Self {
            vptr: &CLASS_FACTORY_VTBL,
            ref_count: AtomicU32::new(1),
            allow_stream,
        }))
    }
}

unsafe extern "system" fn cf_qi(this: *mut c_void, riid: *const GUID, ppv: *mut *mut c_void) -> HRESULT {
    if ppv.is_null() {
        return E_POINTER;
    }
    *ppv = std::ptr::null_mut();
    if riid.is_null() {
        return E_INVALIDARG;
    }
    let g = *riid;
    if g == IID_IUNKNOWN || g == IID_ICLASSFACTORY {
        cf_addref(this);
        *ppv = this;
        S_OK
    } else {
        E_NOINTERFACE
    }
}

unsafe extern "system" fn cf_addref(this: *mut c_void) -> u32 {
    (*(this as *mut ApexClassFactory))
        .ref_count
        .fetch_add(1, Ordering::Relaxed)
        + 1
}

unsafe extern "system" fn cf_release(this: *mut c_void) -> u32 {
    let cf = this as *mut ApexClassFactory;
    let prev = (*cf).ref_count.fetch_sub(1, Ordering::Release);
    if prev == 1 {
        std::sync::atomic::fence(Ordering::Acquire);
        drop(Box::from_raw(cf));
        ACTIVE_OBJECTS.fetch_sub(1, Ordering::Relaxed);
        0
    } else {
        prev - 1
    }
}

unsafe extern "system" fn cf_create_instance(
    this: *mut c_void,
    punk_outer: *mut c_void,
    riid: *const GUID,
    ppv: *mut *mut c_void,
) -> HRESULT {
    if ppv.is_null() {
        return E_POINTER;
    }
    *ppv = std::ptr::null_mut();
    if !punk_outer.is_null() {
        return CLASS_E_NOAGGREGATION;
    }
    let allow_stream = (*(this as *mut ApexClassFactory)).allow_stream;
    let inst = ApexThumbProvider::new(allow_stream);
    let hr = (*inst).qi_impl(riid, ppv);
    ApexThumbProvider::release_impl(inst);
    hr
}

unsafe extern "system" fn cf_lock_server(_this: *mut c_void, flock: i32) -> HRESULT {
    if flock != 0 {
        ACTIVE_OBJECTS.fetch_add(1, Ordering::Relaxed);
    } else {
        ACTIVE_OBJECTS.fetch_sub(1, Ordering::Relaxed);
    }
    S_OK
}

#[no_mangle]
pub unsafe extern "system" fn DllGetClassObject(
    rclsid: *const GUID,
    riid: *const GUID,
    ppv: *mut *mut c_void,
) -> HRESULT {
    if ppv.is_null() {
        return E_POINTER;
    }
    *ppv = std::ptr::null_mut();
    if rclsid.is_null() || riid.is_null() {
        return E_INVALIDARG;
    }
    let clsid = *rclsid;
    let allow_stream = if clsid == CLSID_APEX_STREAM_THUMB {
        true
    } else if clsid == CLSID_APEX_OBJ_THUMB {
        false
    } else {
        return CLASS_E_CLASSNOTAVAILABLE;
    };
    let cf = ApexClassFactory::new(allow_stream);
    let hr = cf_qi(cf as *mut c_void, riid, ppv);
    cf_release(cf as *mut c_void);
    hr
}

#[no_mangle]
pub unsafe extern "system" fn DllCanUnloadNow() -> HRESULT {
    if ACTIVE_OBJECTS.load(Ordering::Acquire) == 0 {
        S_OK
    } else {
        S_FALSE
    }
}

#[cfg(test)]
mod tests {
    use super::*;
    use glam::Vec3;
    use std::io::Write;
    use std::path::Path;

    #[repr(C)]
    struct DIBSECTION_PARTIAL_BITMAP {
        bmType: i32,
        bmWidth: i32,
        bmHeight: i32,
        bmWidthBytes: i32,
        bmPlanes: u16,
        bmBitsPixel: u16,
        bmBits: *mut u8,
    }

    #[cfg(target_os = "windows")]
    #[link(name = "gdi32")]
    extern "system" {
        fn GetObjectW(h: *mut c_void, c: i32, pv: *mut c_void) -> i32;
        fn DeleteObject(ho: *mut c_void) -> i32;
    }

    #[cfg(target_os = "windows")]
    #[repr(C)]
    struct MockIStream {
        lpVtbl: *const IStreamVtbl,
        ref_count: AtomicU32,
        data: Vec<u8>,
        pos: Mutex<usize>,
        name_utf16: Vec<u16>,
    }

    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_qi(
        this: *mut c_void,
        _riid: *const GUID,
        ppv: *mut *mut c_void,
    ) -> HRESULT {
        *(ppv) = this;
        mock_addref(this);
        S_OK
    }
    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_addref(this: *mut c_void) -> u32 {
        (*(this as *mut MockIStream))
            .ref_count
            .fetch_add(1, Ordering::Relaxed)
            + 1
    }
    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_release(this: *mut c_void) -> u32 {
        let s = this as *mut MockIStream;
        let prev = (*s).ref_count.fetch_sub(1, Ordering::Release);
        if prev == 1 {
            std::sync::atomic::fence(Ordering::Acquire);
            drop(Box::from_raw(s));
            0
        } else {
            prev - 1
        }
    }
    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_read(
        this: *mut c_void,
        pv: *mut c_void,
        cb: u32,
        pcb_read: *mut u32,
    ) -> HRESULT {
        let s = &*(this as *mut MockIStream);
        let mut pos = s.pos.lock().unwrap();
        let rem = s.data.len().saturating_sub(*pos);
        let n = (cb as usize).min(rem);
        if n > 0 {
            std::ptr::copy_nonoverlapping(s.data[*pos..].as_ptr(), pv as *mut u8, n);
            *pos += n;
        }
        if !pcb_read.is_null() {
            *pcb_read = n as u32;
        }
        if n < cb as usize {
            S_FALSE
        } else {
            S_OK
        }
    }
    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_write(
        _: *mut c_void,
        _: *const c_void,
        _: u32,
        _: *mut u32,
    ) -> HRESULT {
        E_FAIL
    }
    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_seek(
        this: *mut c_void,
        dlib_move: i64,
        dw_origin: u32,
        plib_new: *mut u64,
    ) -> HRESULT {
        let s = &*(this as *mut MockIStream);
        let mut pos = s.pos.lock().unwrap();
        let base: i64 = match dw_origin {
            0 => 0,
            1 => *pos as i64,
            2 => s.data.len() as i64,
            _ => return E_INVALIDARG,
        };
        let np = (base + dlib_move).clamp(0, s.data.len() as i64) as usize;
        *pos = np;
        if !plib_new.is_null() {
            *plib_new = np as u64;
        }
        S_OK
    }
    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_set_size(_: *mut c_void, _: u64) -> HRESULT {
        E_FAIL
    }
    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_copy_to(
        _: *mut c_void,
        _: *mut c_void,
        _: u64,
        _: *mut u64,
        _: *mut u64,
    ) -> HRESULT {
        E_FAIL
    }
    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_commit(_: *mut c_void, _: u32) -> HRESULT {
        S_OK
    }
    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_revert(_: *mut c_void) -> HRESULT {
        S_OK
    }
    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_lock(_: *mut c_void, _: u64, _: u64, _: u32) -> HRESULT {
        S_OK
    }
    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_unlock(_: *mut c_void, _: u64, _: u64, _: u32) -> HRESULT {
        S_OK
    }
    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_stat(
        this: *mut c_void,
        pstatstg: *mut STATSTG,
        grf_statflag: u32,
    ) -> HRESULT {
        #[link(name = "ole32")]
        extern "system" {
            fn CoTaskMemAlloc(cb: usize) -> *mut c_void;
        }
        let s = &*(this as *mut MockIStream);
        let st = &mut *pstatstg;
        *st = std::mem::zeroed();
        st.type_ = 2;
        st.cbSize = s.data.len() as u64;
        if grf_statflag == STATFLAG_DEFAULT && !s.name_utf16.is_empty() {
            let bytes_n = s.name_utf16.len() * 2;
            let mem = CoTaskMemAlloc(bytes_n) as *mut u16;
            if !mem.is_null() {
                std::ptr::copy_nonoverlapping(s.name_utf16.as_ptr(), mem, s.name_utf16.len());
                st.pwcsName = mem;
            }
        }
        S_OK
    }
    #[cfg(target_os = "windows")]
    unsafe extern "system" fn mock_clone(_: *mut c_void, _: *mut *mut c_void) -> HRESULT {
        E_FAIL
    }

    #[cfg(target_os = "windows")]
    static MOCK_STREAM_VTBL: IStreamVtbl = IStreamVtbl {
        QueryInterface: mock_qi,
        AddRef: mock_addref,
        Release: mock_release,
        Read: mock_read,
        Write: mock_write,
        Seek: mock_seek,
        SetSize: mock_set_size,
        CopyTo: mock_copy_to,
        Commit: mock_commit,
        Revert: mock_revert,
        LockRegion: mock_lock,
        UnlockRegion: mock_unlock,
        Stat: mock_stat,
        Clone: mock_clone,
    };

    fn make_sphere_stl_bytes() -> Vec<u8> {
        let mut tris = Vec::new();
        let n_lat = 12usize;
        let n_lon = 24usize;
        let pt = |i: usize, j: usize| -> [f32; 3] {
            let th = std::f32::consts::PI * (i as f32) / (n_lat as f32);
            let ph = 2.0 * std::f32::consts::PI * (j as f32) / (n_lon as f32);
            [
                4.0 * th.sin() * ph.cos(),
                4.0 * th.sin() * ph.sin(),
                4.0 * th.cos(),
            ]
        };
        for i in 0..n_lat {
            for j in 0..n_lon {
                let p00 = pt(i, j);
                let p10 = pt(i + 1, j);
                let p11 = pt(i + 1, (j + 1) % n_lon);
                let p01 = pt(i, (j + 1) % n_lon);
                let add_tri = |list: &mut Vec<stl_io::Triangle>, a: [f32; 3], b: [f32; 3], c: [f32; 3]| {
                    let va = Vec3::from_array(a);
                    let vb = Vec3::from_array(b);
                    let vc = Vec3::from_array(c);
                    let n = (vb - va).cross(vc - va).normalize_or_zero();
                    list.push(stl_io::Triangle {
                        normal: stl_io::Normal::new(n.to_array()),
                        vertices: [stl_io::Vertex::new(a), stl_io::Vertex::new(b), stl_io::Vertex::new(c)],
                    });
                };
                if i > 0 {
                    add_tri(&mut tris, p00, p10, p01);
                }
                if i + 1 < n_lat {
                    add_tri(&mut tris, p10, p11, p01);
                }
            }
        }
        let mut buf = Vec::new();
        stl_io::write_stl(&mut buf, tris.iter()).unwrap();
        buf
    }

    fn make_colored_ply_binary_bytes() -> Vec<u8> {
        let n_lat = 14usize;
        let n_lon = 28usize;
        let mut verts: Vec<([f32; 3], [u8; 3])> = Vec::new();
        for i in 0..=n_lat {
            let th = std::f32::consts::PI * (i as f32) / (n_lat as f32);
            for j in 0..n_lon {
                let ph = 2.0 * std::f32::consts::PI * (j as f32) / (n_lon as f32);
                let p = [
                    4.2 * th.sin() * ph.cos(),
                    4.2 * th.sin() * ph.sin(),
                    5.0 * th.cos(),
                ];
                let col = if p[2] > 0.2 {
                    [240, 228, 196] // esmalte crema
                } else {
                    [225, 96, 118] // encía rosada
                };
                verts.push((p, col));
            }
        }
        let mut faces: Vec<[u32; 3]> = Vec::new();
        for i in 0..n_lat {
            for j in 0..n_lon {
                let a = (i * n_lon + j) as u32;
                let b = ((i + 1) * n_lon + j) as u32;
                let c = ((i + 1) * n_lon + (j + 1) % n_lon) as u32;
                let d = (i * n_lon + (j + 1) % n_lon) as u32;
                faces.push([a, b, d]);
                faces.push([b, c, d]);
            }
        }
        let hdr = format!(
            "ply\nformat binary_little_endian 1.0\nelement vertex {}\nproperty float x\nproperty float y\nproperty float z\nproperty uchar red\nproperty uchar green\nproperty uchar blue\nelement face {}\nproperty list uchar int vertex_indices\nend_header\n",
            verts.len(),
            faces.len()
        );
        let mut out = hdr.into_bytes();
        for (p, col) in verts {
            for f in p {
                out.extend_from_slice(&f.to_le_bytes());
            }
            out.extend_from_slice(&col);
        }
        for f in faces {
            out.push(3u8);
            for vi in f {
                out.extend_from_slice(&(vi as i32).to_le_bytes());
            }
        }
        out
    }

    fn save_bgra_png(bgra: &[u8], sz: u32, path: &Path) {
        if let Some(par) = path.parent() {
            let _ = std::fs::create_dir_all(par);
        }
        let mut rgba = Vec::with_capacity(bgra.len());
        for px in bgra.chunks_exact(4) {
            let a = px[3];
            if a == 0 {
                rgba.extend_from_slice(&[0, 0, 0, 0]);
            } else {
                let af = a as f32 / 255.0;
                let r = ((px[2] as f32 / af).round()).clamp(0.0, 255.0) as u8;
                let g = ((px[1] as f32 / af).round()).clamp(0.0, 255.0) as u8;
                let b = ((px[0] as f32 / af).round()).clamp(0.0, 255.0) as u8;
                rgba.extend_from_slice(&[r, g, b, a]);
            }
        }
        let img = image::RgbaImage::from_raw(sz, sz, rgba).unwrap();
        img.save(path).unwrap();
    }

    #[test]
    fn test_com_structs_and_transparent_color_thumbnails() {
        assert_eq!(std::mem::size_of::<GUID>(), 16);
        assert_eq!(std::mem::size_of::<STATSTG>(), 80);
        assert_eq!(std::mem::size_of::<BITMAPINFOHEADER>(), 40);

        let scratch_dir = PathBuf::from(
            r"C:\Users\Alejandro\.gemini\antigravity\brain\35cc489d-14f2-4dd4-9a8c-3fc0721e8504\scratch",
        );
        let tmp_dir = std::env::temp_dir().join(format!("apex_thumb_test_{}", std::process::id()));
        let _ = std::fs::remove_dir_all(&tmp_dir);
        std::fs::create_dir_all(&tmp_dir).unwrap();

        #[cfg(target_os = "windows")]
        unsafe {
            // 1. STL via IClassFactory + IInitializeWithStream
            let stl_bytes = make_sphere_stl_bytes();
            let mut cf_ptr: *mut c_void = std::ptr::null_mut();
            assert_eq!(
                DllGetClassObject(&CLSID_APEX_STREAM_THUMB, &IID_ICLASSFACTORY, &mut cf_ptr),
                S_OK
            );
            let cf = &**(cf_ptr as *mut *const IClassFactoryVtbl);
            let mut tp_ptr: *mut c_void = std::ptr::null_mut();
            assert_eq!(
                (cf.CreateInstance)(cf_ptr, std::ptr::null_mut(), &IID_ITHUMBNAILPROVIDER, &mut tp_ptr),
                S_OK
            );
            (cf.Release)(cf_ptr);

            let tp = &**(tp_ptr as *mut *const IThumbnailProviderVtbl);
            let mut init_stream_ptr: *mut c_void = std::ptr::null_mut();
            assert_eq!(
                (tp.QueryInterface)(tp_ptr, &IID_IINITIALIZEWITHSTREAM, &mut init_stream_ptr),
                S_OK
            );
            let strm = Box::into_raw(Box::new(MockIStream {
                lpVtbl: &MOCK_STREAM_VTBL,
                ref_count: AtomicU32::new(1),
                data: stl_bytes,
                pos: Mutex::new(0),
                name_utf16: "crown.stl\0".encode_utf16().collect(),
            }));
            let init_s = &**(init_stream_ptr as *mut *const IInitializeWithStreamVtbl);
            assert_eq!((init_s.Initialize)(init_stream_ptr, strm as *mut c_void, 0), S_OK);
            (init_s.Release)(init_stream_ptr);
            mock_release(strm as *mut c_void);

            let mut hbmp_stl: *mut c_void = std::ptr::null_mut();
            let mut alpha_stl = 0u32;
            assert_eq!((tp.GetThumbnail)(tp_ptr, 128, &mut hbmp_stl, &mut alpha_stl), S_OK);
            assert_eq!(alpha_stl, WTSAT_ARGB);
            assert!(!hbmp_stl.is_null());
            let mut bm: DIBSECTION_PARTIAL_BITMAP = std::mem::zeroed();
            assert!(
                GetObjectW(
                    hbmp_stl,
                    std::mem::size_of::<DIBSECTION_PARTIAL_BITMAP>() as i32,
                    &mut bm as *mut _ as *mut c_void,
                ) > 0
            );
            assert_eq!(bm.bmWidth, 128);
            assert_eq!(bm.bmHeight, 128);
            let stl_px = std::slice::from_raw_parts(bm.bmBits, 128 * 128 * 4);
            assert_eq!(stl_px[3], 0, "Top-left corner pixel must be transparent (alpha=0)");
            let mid = (64 * 128 + 64) * 4;
            assert_eq!(stl_px[mid + 3], 255, "Center pixel must be opaque");
            save_bgra_png(stl_px, 128, &scratch_dir.join("thumb_test_stl.png"));
            DeleteObject(hbmp_stl);
            (tp.Release)(tp_ptr);

            // 2. Colored binary PLY via IInitializeWithStream
            let ply_bytes = make_colored_ply_binary_bytes();
            let mut cf2: *mut c_void = std::ptr::null_mut();
            assert_eq!(
                DllGetClassObject(&CLSID_APEX_STREAM_THUMB, &IID_ICLASSFACTORY, &mut cf2),
                S_OK
            );
            let cf2v = &**(cf2 as *mut *const IClassFactoryVtbl);
            let mut tp2_ptr: *mut c_void = std::ptr::null_mut();
            assert_eq!(
                (cf2v.CreateInstance)(cf2, std::ptr::null_mut(), &IID_ITHUMBNAILPROVIDER, &mut tp2_ptr),
                S_OK
            );
            (cf2v.Release)(cf2);
            let tp2 = &**(tp2_ptr as *mut *const IThumbnailProviderVtbl);
            let mut is2_ptr: *mut c_void = std::ptr::null_mut();
            assert_eq!((tp2.QueryInterface)(tp2_ptr, &IID_IINITIALIZEWITHSTREAM, &mut is2_ptr), S_OK);
            let strm2 = Box::into_raw(Box::new(MockIStream {
                lpVtbl: &MOCK_STREAM_VTBL,
                ref_count: AtomicU32::new(1),
                data: ply_bytes,
                pos: Mutex::new(0),
                name_utf16: "scan_color.ply\0".encode_utf16().collect(),
            }));
            let is2 = &**(is2_ptr as *mut *const IInitializeWithStreamVtbl);
            assert_eq!((is2.Initialize)(is2_ptr, strm2 as *mut c_void, 0), S_OK);
            (is2.Release)(is2_ptr);
            mock_release(strm2 as *mut c_void);

            let mut hbmp_ply: *mut c_void = std::ptr::null_mut();
            let mut alpha_ply = 0u32;
            assert_eq!((tp2.GetThumbnail)(tp2_ptr, 128, &mut hbmp_ply, &mut alpha_ply), S_OK);
            assert_eq!(alpha_ply, WTSAT_ARGB);
            let mut bm2: DIBSECTION_PARTIAL_BITMAP = std::mem::zeroed();
            GetObjectW(
                hbmp_ply,
                std::mem::size_of::<DIBSECTION_PARTIAL_BITMAP>() as i32,
                &mut bm2 as *mut _ as *mut c_void,
            );
            let ply_px = std::slice::from_raw_parts(bm2.bmBits, 128 * 128 * 4);
            assert_eq!(ply_px[3], 0);
            let has_pink_gingiva = ply_px
                .chunks_exact(4)
                .any(|p| p[3] > 200 && p[2] > p[1] + 25);
            assert!(has_pink_gingiva, "PLY thumbnail must preserve gingival red/pink vertex color");
            save_bgra_png(ply_px, 128, &scratch_dir.join("thumb_test_ply.png"));
            DeleteObject(hbmp_ply);
            (tp2.Release)(tp2_ptr);

            // 3. Colored OBJ + MTL + PNG texture via CLSID_APEX_OBJ_THUMB + IInitializeWithFile
            let tex_path = tmp_dir.join("tooth_tex.png");
            let mut tex_img = image::RgbaImage::new(16, 16);
            for (_, _, px) in tex_img.enumerate_pixels_mut() {
                *px = image::Rgba([28, 198, 176, 255]); // turquesa vibrante para verificar textura
            }
            tex_img.save(&tex_path).unwrap();
            std::fs::write(
                tmp_dir.join("model.mtl"),
                "newmtl CrownMat\nKd 1.0 1.0 1.0\nmap_Kd tooth_tex.png\nnewmtl BaseMat\nKd 0.90 0.55 0.20\n",
            )
            .unwrap();
            let obj_path = tmp_dir.join("crown_textured.obj");
            let mut of = std::fs::File::create(&obj_path).unwrap();
            writeln!(of, "mtllib model.mtl").unwrap();
            writeln!(of, "vt 0.5 0.5").unwrap();
            writeln!(of, "v 0.0 0.0 4.0").unwrap();
            writeln!(of, "v -3.0 -2.5 0.0").unwrap();
            writeln!(of, "v 3.0 -2.5 0.0").unwrap();
            writeln!(of, "v 0.0 3.0 0.0").unwrap();
            writeln!(of, "v 0.0 0.0 -3.5").unwrap();
            writeln!(of, "usemtl CrownMat").unwrap();
            writeln!(of, "f 1/1 2/1 3/1").unwrap();
            writeln!(of, "f 1/1 3/1 4/1").unwrap();
            writeln!(of, "f 1/1 4/1 2/1").unwrap();
            writeln!(of, "usemtl BaseMat").unwrap();
            writeln!(of, "f 5 3 2").unwrap();
            writeln!(of, "f 5 4 3").unwrap();
            writeln!(of, "f 5 2 4").unwrap();

            let mut cf3: *mut c_void = std::ptr::null_mut();
            assert_eq!(
                DllGetClassObject(&CLSID_APEX_OBJ_THUMB, &IID_ICLASSFACTORY, &mut cf3),
                S_OK
            );
            let cf3v = &**(cf3 as *mut *const IClassFactoryVtbl);
            let mut tp3_ptr: *mut c_void = std::ptr::null_mut();
            assert_eq!(
                (cf3v.CreateInstance)(cf3, std::ptr::null_mut(), &IID_ITHUMBNAILPROVIDER, &mut tp3_ptr),
                S_OK
            );
            (cf3v.Release)(cf3);
            let tp3 = &**(tp3_ptr as *mut *const IThumbnailProviderVtbl);
            let mut dummy_s: *mut c_void = std::ptr::null_mut();
            assert_eq!(
                (tp3.QueryInterface)(tp3_ptr, &IID_IINITIALIZEWITHSTREAM, &mut dummy_s),
                E_NOINTERFACE,
                "CLSID_APEX_OBJ_THUMB must decline IInitializeWithStream so Explorer uses item/file path for MTL"
            );

            let mut if3_ptr: *mut c_void = std::ptr::null_mut();
            assert_eq!((tp3.QueryInterface)(tp3_ptr, &IID_IINITIALIZEWITHFILE, &mut if3_ptr), S_OK);
            let if3 = &**(if3_ptr as *mut *const IInitializeWithFileVtbl);
            let wpath: Vec<u16> = obj_path
                .to_string_lossy()
                .encode_utf16()
                .chain(std::iter::once(0))
                .collect();
            assert_eq!((if3.Initialize)(if3_ptr, wpath.as_ptr(), 0), S_OK);
            (if3.Release)(if3_ptr);

            let mut hbmp_obj: *mut c_void = std::ptr::null_mut();
            let mut alpha_obj = 0u32;
            assert_eq!((tp3.GetThumbnail)(tp3_ptr, 128, &mut hbmp_obj, &mut alpha_obj), S_OK);
            assert_eq!(alpha_obj, WTSAT_ARGB);
            let mut bm3: DIBSECTION_PARTIAL_BITMAP = std::mem::zeroed();
            GetObjectW(
                hbmp_obj,
                std::mem::size_of::<DIBSECTION_PARTIAL_BITMAP>() as i32,
                &mut bm3 as *mut _ as *mut c_void,
            );
            let obj_px = std::slice::from_raw_parts(bm3.bmBits, 128 * 128 * 4);
            assert_eq!(obj_px[3], 0);
            let has_teal_tex = obj_px
                .chunks_exact(4)
                .any(|p| p[3] > 200 && p[1] > p[2] + 35);
            assert!(has_teal_tex, "OBJ + MTL texture thumbnail must preserve map_Kd teal color");
            save_bgra_png(obj_px, 128, &scratch_dir.join("thumb_test_obj.png"));
            DeleteObject(hbmp_obj);
            (tp3.Release)(tp3_ptr);
        }

        assert_eq!(ACTIVE_OBJECTS.load(Ordering::Acquire), 0);
        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[cfg(target_os = "windows")]
    #[test]
    #[ignore]
    fn test_live_windows_shell_thumbnail_factory() {
        #[repr(C)]
        #[derive(Copy, Clone)]
        struct SIZE {
            cx: i32,
            cy: i32,
        }

        #[repr(C)]
        struct BITMAPINFO_RGB {
            bmiHeader: BITMAPINFOHEADER,
            bmiColors: [u32; 1],
        }

        #[repr(C)]
        struct IShellItemImageFactoryVtbl {
            QueryInterface: unsafe extern "system" fn(*mut c_void, *const GUID, *mut *mut c_void) -> HRESULT,
            AddRef: unsafe extern "system" fn(*mut c_void) -> u32,
            Release: unsafe extern "system" fn(*mut c_void) -> u32,
            GetImage: unsafe extern "system" fn(*mut c_void, SIZE, u32, *mut *mut c_void) -> HRESULT,
        }

        #[link(name = "ole32")]
        extern "system" {
            fn CoInitializeEx(pvReserved: *mut c_void, dwCoInit: u32) -> HRESULT;
            fn CoUninitialize();
        }
        #[link(name = "shell32")]
        extern "system" {
            fn SHCreateItemFromParsingName(
                pszPath: *const u16,
                pbc: *mut c_void,
                riid: *const GUID,
                ppv: *mut *mut c_void,
            ) -> HRESULT;
        }
        #[link(name = "user32")]
        extern "system" {
            fn GetDC(hwnd: *mut c_void) -> *mut c_void;
            fn ReleaseDC(hwnd: *mut c_void, hdc: *mut c_void) -> i32;
        }
        #[link(name = "gdi32")]
        extern "system" {
            fn GetDIBits(
                hdc: *mut c_void,
                hbm: *mut c_void,
                start: u32,
                cLines: u32,
                lpvBits: *mut c_void,
                lpbmi: *mut c_void,
                usage: u32,
            ) -> i32;
        }

        const COINIT_APARTMENTTHREADED: u32 = 2;
        const SIIGBF_THUMBNAILONLY: u32 = 0x08;
        const DIB_RGB_COLORS: u32 = 0;
        const IID_ISHELLITEMIMAGEFACTORY: GUID = GUID {
            data1: 0xBCC1_8B79,
            data2: 0xBA16,
            data3: 0x442F,
            data4: [0x80, 0xC4, 0x8A, 0x59, 0xC3, 0x0C, 0x46, 0x3B],
        };

        let nanos = std::time::SystemTime::now()
            .duration_since(std::time::UNIX_EPOCH)
            .unwrap_or_default()
            .as_nanos();
        let tmp_dir = std::env::temp_dir().join(format!("apex_shell_live_{}_{}", std::process::id(), nanos));
        std::fs::create_dir_all(&tmp_dir).unwrap();
        let scratch_dir = PathBuf::from(
            r"C:\Users\Alejandro\.gemini\antigravity\brain\35cc489d-14f2-4dd4-9a8c-3fc0721e8504\scratch",
        );

        let stl_path = tmp_dir.join("shell_test.stl");
        std::fs::write(&stl_path, make_sphere_stl_bytes()).unwrap();

        let ply_path = tmp_dir.join("shell_test_color.ply");
        std::fs::write(&ply_path, make_colored_ply_binary_bytes()).unwrap();

        let tex_path = tmp_dir.join("tooth_tex.png");
        let mut tex_img = image::RgbaImage::new(16, 16);
        for (_, _, px) in tex_img.enumerate_pixels_mut() {
            *px = image::Rgba([28, 198, 176, 255]);
        }
        tex_img.save(&tex_path).unwrap();
        std::fs::write(
            tmp_dir.join("model.mtl"),
            "newmtl CrownMat\nKd 1.0 1.0 1.0\nmap_Kd tooth_tex.png\nnewmtl BaseMat\nKd 0.90 0.55 0.20\n",
        )
        .unwrap();
        let obj_path = tmp_dir.join("shell_test_textured.obj");
        {
            use std::io::Write;
            let mut of = std::fs::File::create(&obj_path).unwrap();
            writeln!(of, "mtllib model.mtl").unwrap();
            writeln!(of, "vt 0.5 0.5").unwrap();
            writeln!(of, "v 0.0 0.0 4.0").unwrap();
            writeln!(of, "v -3.0 -2.5 0.0").unwrap();
            writeln!(of, "v 3.0 -2.5 0.0").unwrap();
            writeln!(of, "v 0.0 3.0 0.0").unwrap();
            writeln!(of, "v 0.0 0.0 -3.5").unwrap();
            writeln!(of, "usemtl CrownMat").unwrap();
            writeln!(of, "f 1/1 2/1 3/1").unwrap();
            writeln!(of, "f 1/1 3/1 4/1").unwrap();
            writeln!(of, "f 1/1 4/1 2/1").unwrap();
            writeln!(of, "usemtl BaseMat").unwrap();
            writeln!(of, "f 5 3 2").unwrap();
            writeln!(of, "f 5 4 3").unwrap();
            writeln!(of, "f 5 2 4").unwrap();
        }

        unsafe {
            let co_hr = CoInitializeEx(std::ptr::null_mut(), COINIT_APARTMENTTHREADED);
            assert!(co_hr >= 0 || co_hr == 0x8001_0106u32 as i32, "CoInitializeEx failed: 0x{:08X}", co_hr);

            let extract_shell_thumb = |path: &Path, label: &str, out_png: &Path| -> Vec<u8> {
                let wpath: Vec<u16> = path
                    .to_string_lossy()
                    .encode_utf16()
                    .chain(std::iter::once(0))
                    .collect();
                let mut factory_ptr: *mut c_void = std::ptr::null_mut();
                let hr_item = SHCreateItemFromParsingName(
                    wpath.as_ptr(),
                    std::ptr::null_mut(),
                    &IID_ISHELLITEMIMAGEFACTORY,
                    &mut factory_ptr,
                );
                assert_eq!(hr_item, S_OK, "{} SHCreateItemFromParsingName failed: 0x{:08X}", label, hr_item);
                assert!(!factory_ptr.is_null());

                let vtbl = &**(factory_ptr as *mut *const IShellItemImageFactoryVtbl);
                let mut hbmp: *mut c_void = std::ptr::null_mut();
                let hr_img = (vtbl.GetImage)(
                    factory_ptr,
                    SIZE { cx: 256, cy: 256 },
                    SIIGBF_THUMBNAILONLY,
                    &mut hbmp,
                );
                (vtbl.Release)(factory_ptr);
                assert_eq!(hr_img, S_OK, "{} IShellItemImageFactory::GetImage failed: 0x{:08X}", label, hr_img);
                assert!(!hbmp.is_null(), "{} GetImage returned NULL HBITMAP", label);

                let mut bm: DIBSECTION_PARTIAL_BITMAP = std::mem::zeroed();
                let got_obj = GetObjectW(
                    hbmp,
                    std::mem::size_of::<DIBSECTION_PARTIAL_BITMAP>() as i32,
                    &mut bm as *mut _ as *mut c_void,
                );
                assert!(got_obj > 0, "{} GetObjectW failed", label);
                let w = bm.bmWidth.max(1) as u32;
                let h = bm.bmHeight.abs().max(1) as u32;
                assert_eq!(w, 256, "{} expected 256 width, got {}", label, w);
                assert_eq!(h, 256, "{} expected 256 height, got {}", label, h);

                let mut bmi = BITMAPINFO_RGB {
                    bmiHeader: BITMAPINFOHEADER {
                        biSize: std::mem::size_of::<BITMAPINFOHEADER>() as u32,
                        biWidth: w as i32,
                        biHeight: -(h as i32),
                        biPlanes: 1,
                        biBitCount: 32,
                        biCompression: 0,
                        biSizeImage: w * h * 4,
                        biXPelsPerMeter: 0,
                        biYPelsPerMeter: 0,
                        biClrUsed: 0,
                        biClrImportant: 0,
                    },
                    bmiColors: [0],
                };
                let mut bgra = vec![0u8; (w * h * 4) as usize];
                let hdc = GetDC(std::ptr::null_mut());
                let scanlines = GetDIBits(
                    hdc,
                    hbmp,
                    0,
                    h,
                    bgra.as_mut_ptr() as *mut c_void,
                    &mut bmi as *mut _ as *mut c_void,
                    DIB_RGB_COLORS,
                );
                ReleaseDC(std::ptr::null_mut(), hdc);
                DeleteObject(hbmp);
                assert_eq!(scanlines, h as i32, "{} GetDIBits returned {}", label, scanlines);

                let opaque_cnt = bgra.chunks_exact(4).filter(|p| p[3] > 200).count();
                let total_px = (w * h) as usize;
                println!(
                    "[Live Shell {}] {}x{} top_left_alpha={} opaque={}/{}",
                    label, w, h, bgra[3], opaque_cnt, total_px
                );
                assert_eq!(bgra[3], 0, "{} top-left corner pixel must be transparent (alpha=0)", label);
                assert!(
                    opaque_cnt * 20 > total_px,
                    "{} opaque pixel count {} must be > 5% of {}",
                    label,
                    opaque_cnt,
                    total_px
                );
                save_bgra_png(&bgra, w, out_png);
                bgra
            };

            let _stl_bgra = extract_shell_thumb(
                &stl_path,
                "STL",
                &scratch_dir.join("shell_live_stl.png"),
            );
            let ply_bgra = extract_shell_thumb(
                &ply_path,
                "PLY",
                &scratch_dir.join("shell_live_ply.png"),
            );
            let has_pink_gingiva = ply_bgra
                .chunks_exact(4)
                .any(|p| p[3] > 200 && p[2] > p[1].saturating_add(25));
            assert!(has_pink_gingiva, "Live Shell PLY thumbnail must preserve pink gingiva color");

            let obj_bgra = extract_shell_thumb(
                &obj_path,
                "OBJ",
                &scratch_dir.join("shell_live_obj.png"),
            );
            let has_teal_tex = obj_bgra
                .chunks_exact(4)
                .any(|p| p[3] > 200 && p[1] > p[2].saturating_add(35));
            assert!(has_teal_tex, "Live Shell OBJ + MTL thumbnail must preserve teal map_Kd texture");

            if co_hr >= 0 {
                CoUninitialize();
            }
        }

        let _ = std::fs::remove_dir_all(&tmp_dir);
    }

    #[test]
    fn test_eoff_binary_and_textured_transparent_thumbnail() {
        let mut eoff = Vec::new();
        eoff.extend_from_slice(b"OFF BINARY\n");
        eoff.extend_from_slice(&4i32.to_le_bytes());
        eoff.extend_from_slice(&4i32.to_le_bytes());
        eoff.extend_from_slice(&6i32.to_le_bytes());
        for v in [
            [0.0_f32, 0.0, 0.0],
            [10.0, 0.0, 0.0],
            [5.0, 10.0, 0.0],
            [5.0, 3.0, 10.0],
        ] {
            for c in v {
                eoff.extend_from_slice(&c.to_le_bytes());
            }
        }
        for f in [[0u32, 2, 1], [0, 1, 3], [1, 2, 3], [2, 0, 3]] {
            eoff.extend_from_slice(&3u16.to_le_bytes());
            for idx in f {
                eoff.extend_from_slice(&idx.to_le_bytes());
            }
        }
        let push_tag = |buf: &mut Vec<u8>, s: &str| {
            let mut arr = [0u8; 25];
            let b = s.as_bytes();
            arr[..b.len().min(25)].copy_from_slice(&b[..b.len().min(25)]);
            buf.extend_from_slice(&arr);
        };
        push_tag(&mut eoff, "IGD_EXTENSION");
        push_tag(&mut eoff, "TEXTURE_COORDINATES");
        eoff.extend_from_slice(&(4u32 * 12).to_le_bytes());
        for _ in 0..4 {
            eoff.extend_from_slice(&0.5_f32.to_le_bytes());
            eoff.extend_from_slice(&0.5_f32.to_le_bytes());
            eoff.extend_from_slice(&0.0_f32.to_le_bytes());
        }
        push_tag(&mut eoff, "END_EXTENSION");
        push_tag(&mut eoff, "IGD_EXTENSION");
        push_tag(&mut eoff, "TEXTURE_IMAGE");
        eoff.extend_from_slice(&(12u32 + 16).to_le_bytes());
        eoff.extend_from_slice(&2u32.to_le_bytes());
        eoff.extend_from_slice(&2u32.to_le_bytes());
        eoff.extend_from_slice(&32u32.to_le_bytes());
        for _ in 0..4 {
            eoff.extend_from_slice(&[20u8, 200u8, 40u8, 255u8]); // BGRA verde brillante
        }
        push_tag(&mut eoff, "END_EXTENSION");

        let mesh = mesh_loader::ThumbMesh::load_from_bytes(&eoff, Some("tooth.eoff"), None)
            .expect("ThumbMesh debe cargar .eoff con textura");
        assert_eq!(mesh.positions.len(), 4);
        assert_eq!(mesh.indices.len(), 4);
        assert!(mesh.has_color, "ThumbMesh debe extraer colores de TEXTURE_IMAGE en .eoff");

        let bgra = raster::render_thumbnail_bgra_premul(&mesh, 128);
        assert_eq!(bgra.len(), 128 * 128 * 4);
        assert_eq!(bgra[3], 0, "Fondo de miniatura .eoff debe ser 100% transparente");
        let opaque_green = bgra
            .chunks_exact(4)
            .filter(|p| p[3] > 200 && p[1] > p[0].saturating_add(30))
            .count();
        assert!(opaque_green > 100, "Miniatura .eoff debe renderizar la malla verde texturizada");
    }
}
