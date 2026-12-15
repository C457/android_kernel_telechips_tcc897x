obj-$(CONFIG_TCC_VPU_DRV) += jpu_lib.o

ifeq ($(CONFIG_ARCH_TCC897X),y)
jpu_lib-y := jpu_lib_prebuilt.o
ifeq ($(CONFIG_TCC_VPU_DRV),m)
jpu_lib-y += jpu_export.o
endif
else
jpu_lib-y += jpu_library.o
endif
