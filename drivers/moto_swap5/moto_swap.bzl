load("//soc-repo:kleaf-scripts/moto/moto_modules_define.bzl", "moto_ddk_module")
load("//soc-repo:moto_product.bzl", "build_target", "build_variant")

# Mapping of SoC/build targets to their respective kernel versions.
# Art platform (e.g., SM8975) uses 6.18; Canoe platform (e.g., SM8850) uses 6.12.
_TARGET_KERNEL_VERSION_MAP = {
    "art": "6.18",
    "canoe": "6.12",
}

def define_modules():
    deps_list = [
        "//soc-repo:mm/zsmalloc",
    ]

    cflags = ["-Wframe-larger-than=4096"]

    # Determine the kernel version based on build_target
    kernel_version = _TARGET_KERNEL_VERSION_MAP.get(build_target, "6.12")

    if kernel_version == "6.18":
        moto_ddk_module(
            name = "moto_swap5",
            srcs = [
                "zram-6.18/zcomp.c",
                "zram-6.18/zcomp.h",
                "zram-6.18/zram_drv.c",
                "zram-6.18/zram_drv.h",
                "zram-6.18/zram_drv_internal.h",
                "zram-6.18/zram_ext.c",
                "zram-6.18/zram_ext.h",
                "zram-6.18/madvise.c",
                "zram-6.18/zram_ioctl.c",
                "zram-6.18/zram_ioctl.h",
                "zram-6.18/backend_lz4.c",
                "zram-6.18/backend_lzo.c",
                "zram-6.18/backend_lzorle.c",
                "zram-6.18/backend_lz4.h",
                "zram-6.18/backend_lzo.h",
                "zram-6.18/backend_lzorle.h",
            ],
            copts = cflags + [
                "-DCONFIG_ZRAM_EXT",
                "-DCONFIG_ZRAM_WRITEBACK",
                "-DCONFIG_ZRAM_ANDROID_IOCTL",
                "-DCONFIG_ZRAM_MEMORY_TRACKING",
                "-DCONFIG_ZRAM_TRACK_ENTRY_ACTIME",
                "-DCONFIG_ZRAM_MULTI_COMP",
                "-DCONFIG_ZRAM_BACKEND_LZ4",
                "-DCONFIG_ZRAM_BACKEND_LZO",
            ],
            deps_ext = deps_list,
        )
    else:
        # Default to 6.12
        moto_ddk_module(
            name = "moto_swap5",
            srcs = [
                "zram-6.12/zcomp.c",
                "zram-6.12/zram_drv.c",
                "zram-6.12/zcomp.h",
                "zram-6.12/zram_drv.h",
                "zram-6.12/zram_drv_internal.h",
                "zram-6.12/zram_ext.c",
                "zram-6.12/zram_ext.h",
                "zram-6.12/madvise.c",
                "zram-6.12/backend_deflate.c",
                "zram-6.12/backend_lz4.c",
                "zram-6.12/backend_lz4hc.c",
                "zram-6.12/backend_lzo.c",
                "zram-6.12/backend_lzorle.c",
                "zram-6.12/backend_zstd.c",
                "zram-6.12/backend_deflate.h",
                "zram-6.12/backend_lz4.h",
                "zram-6.12/backend_lz4hc.h",
                "zram-6.12/backend_lzo.h",
                "zram-6.12/backend_lzorle.h",
                "zram-6.12/backend_zstd.h",
            ],
            copts = cflags + [
                "-DCONFIG_VENDOR_ZRAM_WRITEBACK",
                "-DCONFIG_ZRAM_EXT",
            ],
            deps_ext = deps_list,
        )
