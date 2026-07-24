LOCAL_MODULE_DDK_BUILD := true

_is_active_for_product := $(filter $(notdir $(LOCAL_MODULE)) $(basename $(notdir $(LOCAL_MODULE))), $(notdir $(BOARD_VENDOR_KERNEL_MODULES) $(BOARD_VENDOR_RAMDISK_KERNEL_MODULES) $(BOARD_SYSTEM_KERNEL_MODULES) $(BOARD_VENDOR_RAMDISK_KERNEL_MODULES_LOAD) $(BOARD_VENDOR_RAMDISK_RECOVERY_KERNEL_MODULES_LOAD) $(PRODUCT_PACKAGES)))

ifneq ($(_is_active_for_product),)

include device/qcom/common/dlkm/Build_external_kernelmodule.mk

endif # _is_active_for_product
