LOCAL_MODULE_DDK_BUILD := true

_is_active_for_product := $(filter $(notdir $(LOCAL_MODULE)) $(basename $(notdir $(LOCAL_MODULE))), $(notdir $(BOARD_VENDOR_KERNEL_MODULES) $(BOARD_VENDOR_RAMDISK_KERNEL_MODULES) $(BOARD_SYSTEM_KERNEL_MODULES) $(BOARD_VENDOR_RAMDISK_KERNEL_MODULES_LOAD) $(BOARD_VENDOR_RAMDISK_RECOVERY_KERNEL_MODULES_LOAD) $(PRODUCT_PACKAGES)))

ifneq ($(_is_active_for_product),)

include device/qcom/common/dlkm/Build_external_kernelmodule.mk

ifeq ($(PRODUCT_16K_DEVELOPER_OPTION),true)
_16k_module_name := $(notdir $(LOCAL_MODULE))

_16k_1st_stage_modules_load_file := $(KERNEL_PREBUILT_DIR)/16k/modules.load
ifeq ($(wildcard $(_16k_1st_stage_modules_load_file)),)
_16k_first_stage_list :=
else
_16k_first_stage_list := $(notdir $(file < $(_16k_1st_stage_modules_load_file)))
endif
_16k_first_stage_list += $(notdir $(16K_FIRST_STAGE_EXTRA))
_16k_is_first_stage := $(filter $(_16k_module_name), $(_16k_first_stage_list))
_16k_reconstructed_install_dir := $(if $(_16k_is_first_stage),$(KERNEL_MODULES_OUT_16K),$(KERNEL_MODULES_OUT_16K_2ND_STAGE))

BOARD_VENDOR_KERNEL_MODULES_2ND_STAGE_16KB_MODE := $(filter-out %/$(_16k_module_name), $(BOARD_VENDOR_KERNEL_MODULES_2ND_STAGE_16KB_MODE))
BOARD_VENDOR_KERNEL_MODULES_2ND_STAGE_16KB_MODE += $(_16k_module_name)

$(TARGET_KERNEL_DIR_16K)/$(_16k_module_name): $(_16k_reconstructed_install_dir)/$(_16k_module_name)
	@mkdir -p $(dir $@)
	@cp -f $< $@

endif # PRODUCT_16K_DEVELOPER_OPTION
endif # _is_active_for_product
