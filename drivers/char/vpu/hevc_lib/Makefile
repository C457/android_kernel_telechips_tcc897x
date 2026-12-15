obj-$(CONFIG_TCC_VPU_DRV) += hevc_lib.o

ifeq ($(CONFIG_ARCH_TCC897X),y)
hevc_lib-y := hevc_lib_prebuilt.o
ifeq ($(CONFIG_TCC_VPU_DRV),m)
hevc_lib-y += hevc_export.o
endif
else
hevc_lib-y += hevc_library.o
endif
