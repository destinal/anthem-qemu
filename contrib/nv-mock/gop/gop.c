/*
 * nv-mock GOP: a UEFI graphics output driver for QEMU's nv-mock device, as a real card's VBIOS carries one.
 * It binds to the mock (vendor 10de, a display class, its data block in the ROM), reports one mode whose framebuffer
 * is BAR1 + 0 (video memory offset 0, BAR1 in physical mode, where the device's console shows it), draws with the
 * CPU, and publishes the device's EDID. It programs nothing: the mode is the one QEMU wrote into the ROM.
 * Built with clang and lld-link alone (build.sh); the UEFI definitions below follow the UEFI 2.10 specification.
 * SPDX-License-Identifier: MIT
 */
typedef unsigned long long UINT64, UINTN;
typedef unsigned int UINT32;
typedef unsigned short UINT16, CHAR16;
typedef unsigned char UINT8, BOOLEAN;
typedef UINTN EFI_STATUS;
typedef void *EFI_HANDLE;
#define EFIAPI __attribute__((ms_abi))
#define EFI_SUCCESS 0
#define EFI_ERR(n) (0x8000000000000000ULL | (n))
#define EFI_INVALID_PARAMETER EFI_ERR(2)
#define EFI_UNSUPPORTED EFI_ERR(3)
#define EFI_OUT_OF_RESOURCES EFI_ERR(9)

typedef struct { UINT32 a; UINT16 b, c; UINT8 d[8]; } EFI_GUID;

typedef struct {
    UINT64 Signature; UINT32 Revision, HeaderSize, CRC32, Reserved;
} EFI_TABLE_HEADER;

typedef struct {
    EFI_TABLE_HEADER Hdr;
    void *RaiseTPL, *RestoreTPL;
    void *AllocatePages, *FreePages, *GetMemoryMap;
    EFI_STATUS (EFIAPI *AllocatePool)(UINT32 type, UINTN size, void **buf);
    EFI_STATUS (EFIAPI *FreePool)(void *buf);
    void *CreateEvent, *SetTimer, *WaitForEvent, *SignalEvent, *CloseEvent, *CheckEvent;
    EFI_STATUS (EFIAPI *InstallProtocolInterface)(EFI_HANDLE *h, const EFI_GUID *g, UINT32 type, void *iface);
    void *ReinstallProtocolInterface;
    EFI_STATUS (EFIAPI *UninstallProtocolInterface)(EFI_HANDLE h, const EFI_GUID *g, void *iface);
    void *HandleProtocol, *Reserved, *RegisterProtocolNotify, *LocateHandle, *LocateDevicePath, *InstallConfigurationTable;
    void *LoadImage, *StartImage, *Exit, *UnloadImage, *ExitBootServices;
    void *GetNextMonotonicCount, *Stall, *SetWatchdogTimer;
    void *ConnectController, *DisconnectController;
    EFI_STATUS (EFIAPI *OpenProtocol)(EFI_HANDLE h, const EFI_GUID *g, void **iface, EFI_HANDLE agent, EFI_HANDLE ctl,
                                      UINT32 attr);
    EFI_STATUS (EFIAPI *CloseProtocol)(EFI_HANDLE h, const EFI_GUID *g, EFI_HANDLE agent, EFI_HANDLE ctl);
} EFI_BOOT_SERVICES;

typedef struct {
    EFI_TABLE_HEADER Hdr;
    CHAR16 *FirmwareVendor; UINT32 FirmwareRevision;
    EFI_HANDLE ConsoleInHandle; void *ConIn; EFI_HANDLE ConsoleOutHandle; void *ConOut;
    EFI_HANDLE StandardErrorHandle; void *StdErr; void *RuntimeServices;
    EFI_BOOT_SERVICES *BootServices;
} EFI_SYSTEM_TABLE;

#define OPEN_BY_DRIVER 0x10
#define OPEN_GET_PROTOCOL 0x02
#define EfiBootServicesData 4

typedef struct EFI_PCI_IO EFI_PCI_IO;
typedef struct { EFI_STATUS (EFIAPI *Read)(EFI_PCI_IO *, UINT32 w, UINT32 off, UINTN n, void *buf);
                 EFI_STATUS (EFIAPI *Write)(EFI_PCI_IO *, UINT32 w, UINT32 off, UINTN n, void *buf); } PCI_IO_CFG;
typedef struct { void *Read, *Write; } PCI_IO_ACCESS;
struct EFI_PCI_IO {
    void *PollMem, *PollIo;
    PCI_IO_ACCESS Mem, Io;
    PCI_IO_CFG Pci;
    void *CopyMem, *Map, *Unmap, *AllocateBuffer, *FreeBuffer, *Flush, *GetLocation;
    EFI_STATUS (EFIAPI *Attributes)(EFI_PCI_IO *, UINT32 op, UINT64 attr, UINT64 *result);
    void *GetBarAttributes, *SetBarAttributes;
    UINT64 RomSize;
    void *RomImage;
};
#define PciWidthUint32 2
#define PciWidthUint16 1
#define PciAttrGet 0
#define PciAttrEnable 2
#define PciAttrSupported 4
#define PCI_ATTR_IO 0x100
#define PCI_ATTR_MEMORY 0x200
#define PCI_ATTR_BUS_MASTER 0x400

typedef struct EFI_DRIVER_BINDING EFI_DRIVER_BINDING;
struct EFI_DRIVER_BINDING {
    EFI_STATUS (EFIAPI *Supported)(EFI_DRIVER_BINDING *, EFI_HANDLE ctl, void *rdp);
    EFI_STATUS (EFIAPI *Start)(EFI_DRIVER_BINDING *, EFI_HANDLE ctl, void *rdp);
    EFI_STATUS (EFIAPI *Stop)(EFI_DRIVER_BINDING *, EFI_HANDLE ctl, UINTN n, EFI_HANDLE *children);
    UINT32 Version;
    EFI_HANDLE ImageHandle, DriverBindingHandle;
};

typedef struct {
    UINT32 Version, HorizontalResolution, VerticalResolution, PixelFormat;
    UINT32 RedMask, GreenMask, BlueMask, ReservedMask;
    UINT32 PixelsPerScanLine;
} GOP_MODE_INFO;
typedef struct {
    UINT32 MaxMode, Mode;
    GOP_MODE_INFO *Info;
    UINTN SizeOfInfo;
    UINT64 FrameBufferBase;
    UINTN FrameBufferSize;
} GOP_MODE;
typedef struct { UINT8 Blue, Green, Red, Reserved; } BLT_PIXEL;
typedef struct GOP GOP;
struct GOP {
    EFI_STATUS (EFIAPI *QueryMode)(GOP *, UINT32 mode, UINTN *size, GOP_MODE_INFO **info);
    EFI_STATUS (EFIAPI *SetMode)(GOP *, UINT32 mode);
    EFI_STATUS (EFIAPI *Blt)(GOP *, BLT_PIXEL *buf, UINTN op, UINTN sx, UINTN sy, UINTN dx, UINTN dy, UINTN w, UINTN h,
                             UINTN delta);
    GOP_MODE *Mode;
};
typedef struct { UINT32 SizeOfEdid; UINT8 *Edid; } EDID_PROTOCOL;

static const EFI_GUID guid_binding = { 0x18a031ab, 0xb443, 0x4d1a, { 0xa5, 0xc0, 0x0c, 0x09, 0x26, 0x1e, 0x9f, 0x71 } };
static const EFI_GUID guid_pciio = { 0x4cf5b200, 0x68b8, 0x4ca5, { 0x9e, 0xec, 0xb2, 0x3e, 0x3f, 0x50, 0x02, 0x9a } };
static const EFI_GUID guid_gop = { 0x9042a9de, 0x23dc, 0x4a38, { 0x96, 0xfb, 0x7a, 0xde, 0xd0, 0x80, 0x51, 0x6a } };
static const EFI_GUID guid_edid_disc = { 0x1c0c34f6, 0xd380, 0x41fa, { 0xa0, 0x49, 0x8a, 0xd0, 0x6c, 0x1a, 0x66, 0xaa } };
static const EFI_GUID guid_edid_act = { 0xbd8c1056, 0x9f36, 0x44ec, { 0x92, 0xa8, 0xa6, 0x33, 0x7f, 0x81, 0x79, 0x86 } };

/* the device's data block in its ROM (hw/display/nv-mock.c, NvMockGopInfo) */
typedef struct __attribute__((packed)) {
    char magic[8];
    UINT32 version, width, height, pitch, fb_bar, fb_offset, edid_len;
    UINT8 edid[256];
} GOP_INFO;

static EFI_BOOT_SERVICES *bs;
static EFI_DRIVER_BINDING binding;

typedef struct {
    GOP gop;
    GOP_MODE mode;
    GOP_MODE_INFO info;
    EDID_PROTOCOL edid;
    EFI_PCI_IO *pci;
    UINT8 edid_data[256];
} DEV;

void *memset(void *d, int c, UINTN n) { UINT8 *p = d; while (n--) *p++ = (UINT8)c; return d; }
void *memcpy(void *d, const void *s, UINTN n) { UINT8 *p = d; const UINT8 *q = s; while (n--) *p++ = *q++; return d; }

static const GOP_INFO *find_info(EFI_PCI_IO *pci)
{
    const UINT8 *rom = pci->RomImage;
    UINT64 i;
    if (!rom) return 0;
    for (i = 0; i + sizeof(GOP_INFO) <= pci->RomSize; i += 16) {
        const char *m = (const char *)rom + i;
        if (m[0] == 'N' && m[1] == 'V' && m[2] == 'M' && m[3] == 'K' && m[4] == 'G' && m[5] == 'O' && m[6] == 'P' &&
            m[7] == '1')
            return (const GOP_INFO *)m;
    }
    return 0;
}

static EFI_STATUS EFIAPI supported(EFI_DRIVER_BINDING *self, EFI_HANDLE ctl, void *rdp)
{
    EFI_PCI_IO *pci;
    UINT32 id = 0, cls = 0;
    EFI_STATUS st = bs->OpenProtocol(ctl, &guid_pciio, (void **)&pci, self->DriverBindingHandle, ctl, OPEN_BY_DRIVER);
    if (st) return st;
    pci->Pci.Read(pci, PciWidthUint32, 0x00, 1, &id);
    pci->Pci.Read(pci, PciWidthUint32, 0x08, 1, &cls);
    st = ((id & 0xffff) == 0x10de && (cls >> 24) == 0x03 && find_info(pci)) ? EFI_SUCCESS : EFI_UNSUPPORTED;
    bs->CloseProtocol(ctl, &guid_pciio, self->DriverBindingHandle, ctl);
    return st;
}

static EFI_STATUS EFIAPI query_mode(GOP *g, UINT32 mode, UINTN *size, GOP_MODE_INFO **info)
{
    DEV *d = (DEV *)g;
    if (mode != 0 || !size || !info) return EFI_INVALID_PARAMETER;
    if (bs->AllocatePool(EfiBootServicesData, sizeof(GOP_MODE_INFO), (void **)info)) return EFI_OUT_OF_RESOURCES;
    **info = d->info;
    *size = sizeof(GOP_MODE_INFO);
    return EFI_SUCCESS;
}

static EFI_STATUS EFIAPI set_mode(GOP *g, UINT32 mode)
{
    DEV *d = (DEV *)g;
    UINT32 *fb = (UINT32 *)d->mode.FrameBufferBase;
    UINTN i, n = d->mode.FrameBufferSize / 4;
    if (mode != 0) return EFI_UNSUPPORTED;
    for (i = 0; i < n; i++) fb[i] = 0;
    return EFI_SUCCESS;
}

static EFI_STATUS EFIAPI blt(GOP *g, BLT_PIXEL *buf, UINTN op, UINTN sx, UINTN sy, UINTN dx, UINTN dy, UINTN w, UINTN h,
                             UINTN delta)
{
    DEV *d = (DEV *)g;
    UINT32 *fb = (UINT32 *)d->mode.FrameBufferBase, *bp = (UINT32 *)buf;
    UINTN W = d->info.HorizontalResolution, H = d->info.VerticalResolution, P = d->info.PixelsPerScanLine, x, y;
    if (!w || !h) return EFI_INVALID_PARAMETER;
    if (!delta) delta = w * 4;
    switch (op) {
    case 0: /* EfiBltVideoFill */
        if (dx + w > W || dy + h > H) return EFI_INVALID_PARAMETER;
        for (y = 0; y < h; y++) for (x = 0; x < w; x++) fb[(dy + y) * P + dx + x] = bp[0];
        return EFI_SUCCESS;
    case 1: /* EfiBltVideoToBltBuffer */
        if (sx + w > W || sy + h > H) return EFI_INVALID_PARAMETER;
        for (y = 0; y < h; y++) for (x = 0; x < w; x++)
            ((UINT32 *)((UINT8 *)buf + (dy + y) * delta))[dx + x] = fb[(sy + y) * P + sx + x];
        return EFI_SUCCESS;
    case 2: /* EfiBltBufferToVideo */
        if (dx + w > W || dy + h > H) return EFI_INVALID_PARAMETER;
        for (y = 0; y < h; y++) for (x = 0; x < w; x++)
            fb[(dy + y) * P + dx + x] = ((UINT32 *)((UINT8 *)buf + (sy + y) * delta))[sx + x];
        return EFI_SUCCESS;
    case 3: /* EfiBltVideoToVideo: rows in the order that does not overwrite the source */
        if (sx + w > W || sy + h > H || dx + w > W || dy + h > H) return EFI_INVALID_PARAMETER;
        if (dy <= sy) {
            for (y = 0; y < h; y++) memcpy(&fb[(dy + y) * P + dx], &fb[(sy + y) * P + sx], w * 4);
        } else {
            for (y = h; y-- > 0;) memcpy(&fb[(dy + y) * P + dx], &fb[(sy + y) * P + sx], w * 4);
        }
        return EFI_SUCCESS;
    }
    return EFI_INVALID_PARAMETER;
}

static EFI_STATUS EFIAPI start(EFI_DRIVER_BINDING *self, EFI_HANDLE ctl, void *rdp)
{
    EFI_PCI_IO *pci;
    const GOP_INFO *gi;
    DEV *d;
    UINT32 lo = 0, hi = 0;
    UINT64 supp = 0;
    EFI_STATUS st = bs->OpenProtocol(ctl, &guid_pciio, (void **)&pci, self->DriverBindingHandle, ctl, OPEN_BY_DRIVER);
    if (st) return st;
    gi = find_info(pci);
    if (!gi || gi->fb_bar != 1) goto fail;
    /* memory decoding on (and I/O and bus master, as the platform allows) */
    pci->Attributes(pci, PciAttrSupported, 0, &supp);
    pci->Attributes(pci, PciAttrEnable, supp & (PCI_ATTR_IO | PCI_ATTR_MEMORY | PCI_ATTR_BUS_MASTER), 0);
    pci->Pci.Read(pci, PciWidthUint32, 0x14, 1, &lo);
    pci->Pci.Read(pci, PciWidthUint32, 0x18, 1, &hi);
    if (bs->AllocatePool(EfiBootServicesData, sizeof(DEV), (void **)&d)) goto fail;
    memset(d, 0, sizeof(*d));
    d->pci = pci;
    d->info.Version = 0;
    d->info.HorizontalResolution = gi->width;
    d->info.VerticalResolution = gi->height;
    d->info.PixelFormat = 1;                            /* PixelBlueGreenRedReserved8BitPerColor */
    d->info.PixelsPerScanLine = gi->pitch / 4;
    d->mode.MaxMode = 1;
    d->mode.Mode = 0;
    d->mode.Info = &d->info;
    d->mode.SizeOfInfo = sizeof(GOP_MODE_INFO);
    d->mode.FrameBufferBase = ((((UINT64)hi << 32) | lo) & ~0xfULL) + gi->fb_offset;
    d->mode.FrameBufferSize = (UINTN)gi->pitch * gi->height;
    d->gop.QueryMode = query_mode;
    d->gop.SetMode = set_mode;
    d->gop.Blt = blt;
    d->gop.Mode = &d->mode;
    set_mode(&d->gop, 0);
    st = bs->InstallProtocolInterface(&ctl, &guid_gop, 0, &d->gop);
    if (st) goto fail;
    if (gi->edid_len && gi->edid_len <= sizeof(d->edid_data)) {
        memcpy(d->edid_data, gi->edid, gi->edid_len);
        d->edid.SizeOfEdid = gi->edid_len;
        d->edid.Edid = d->edid_data;
        bs->InstallProtocolInterface(&ctl, &guid_edid_disc, 0, &d->edid);
        bs->InstallProtocolInterface(&ctl, &guid_edid_act, 0, &d->edid);
    }
    return EFI_SUCCESS;
fail:
    bs->CloseProtocol(ctl, &guid_pciio, self->DriverBindingHandle, ctl);
    return st ? st : EFI_UNSUPPORTED;
}

static EFI_STATUS EFIAPI stop(EFI_DRIVER_BINDING *self, EFI_HANDLE ctl, UINTN n, EFI_HANDLE *children)
{
    return EFI_UNSUPPORTED;     /* a boot display stays */
}

EFI_STATUS EFIAPI efi_main(EFI_HANDLE image, EFI_SYSTEM_TABLE *st)
{
    bs = st->BootServices;
    binding.Supported = supported;
    binding.Start = start;
    binding.Stop = stop;
    binding.Version = 0x10;
    binding.ImageHandle = image;
    binding.DriverBindingHandle = image;
    return bs->InstallProtocolInterface(&binding.DriverBindingHandle, &guid_binding, 0, &binding);
}
