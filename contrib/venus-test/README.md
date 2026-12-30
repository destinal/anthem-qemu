# venus-test: virtio-gpu 3D with Venus, checked from a Linux guest

A small Linux guest that proves QEMU's `virtio-gpu-gl` passes Vulkan through to the host GPU with Venus
(virglrenderer's Vulkan forwarding): `vulkaninfo` in the guest, a compute check, an offscreen render with a checksum,
transfer speeds and frame rates. No window opens on the host (`-display egl-headless`).

## Building QEMU with virglrenderer

The fork's code needs no change; it needs virglrenderer (MIT) built with Venus, and QEMU configured against it:

    git clone -b virglrenderer-1.3.0 https://gitlab.freedesktop.org/virgl/virglrenderer.git
    meson setup build-virgl virglrenderer --prefix=$PREFIX --libdir=lib --buildtype=release -Dvenus=true
    ninja -C build-virgl install
    PKG_CONFIG_PATH=$PREFIX/lib/pkgconfig ./configure --target-list=x86_64-softmmu --enable-kvm --enable-slirp \
        --enable-vnc --disable-docs --disable-werror --enable-virglrenderer --enable-opengl \
        --extra-ldflags=-Wl,-rpath,$PREFIX/lib

virglrenderer's build needs epoxy, libdrm, gbm and the Vulkan loader's pkg-config file; QEMU's `--enable-opengl`
needs epoxy and gbm. QEMU starts `$PREFIX/libexec/virgl_render_server` for Venus (or `RENDER_SERVER_EXEC_PATH`).
`-device virtio-gpu-gl-pci,help` (or `virtio-vga-gl`) then lists `venus`, `blob`, `hostmem` and `drm_native_context`.

## The guest

    BUSYBOX=/path/to/static/busybox VENUS_ICD=/path/to/libvulkan_virtio.so VENUS_JSON=/path/to/virtio_icd.json \
        ./build.sh
    QEMU=/path/to/qemu-system-x86_64 ./run.sh venus venus          # Venus, every host GPU
    QEMU=... ./run.sh nvidia venus VK_DRIVER_FILES=/usr/share/vulkan/icd.d/nvidia_icd.json
    QEMU=... ./run.sh lvp lvp                                       # lavapipe inside the guest, for comparison

The guest runs the host's own kernel (virtio-gpu as a module) and the host's own libraries, so build and run it on the
same host. The QEMU line is:

    -machine q35,accel=kvm,memory-backend=mem -object memory-backend-memfd,id=mem,size=4G,share=on
    -device virtio-gpu-gl-pci,venus=on,blob=on,hostmem=4G -display egl-headless,rendernode=/dev/dri/renderD128

`vktest`'s render checksum is the same bytes as the host driver gives natively (it is the same driver), so compare
it with `vktest render` run on the host with the same `VK_DRIVER_FILES`.

## NVIDIA: one known slowdown

virglrenderer's render server signals the guest's fences through host `VkFence`s created exportable as sync fds.
NVIDIA's driver (seen with 620.85.02) wakes `vkWaitForFences` on such a fence only about every 10 ms, so a guest
that submits once per frame and waits tops out near 290 frames a second, whatever the GPU could do. `vktest render`
with `VKTEST_EXPORT_FENCE=1` shows the same cap natively on the host. Making those fences plain (a virglrenderer
change; QEMU never asks for fence fds) brings the guest to the host's own frame rate.

## Closing

`quit-test.sh OUT ROUNDS QEMU...` starts QEMU with `virtio-vga-gl` and no guest, sends `quit` and reads the exit code.
On a Radeon (Mesa 26.3.3) a QEMU without "ui/egl: fix render node cleanup order" fails every round: SIGSEGV in
libgallium, or a hang where freed memory is filled with a pattern. The GBM device went before the EGL display that uses it.
