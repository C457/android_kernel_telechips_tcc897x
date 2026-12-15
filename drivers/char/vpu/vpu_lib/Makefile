obj-$(CONFIG_TCC_VPU_DRV) += vpu_lib.o

ifeq ($(CONFIG_ARCH_TCC897X),y)
vpu_lib-y := vpu_lib_prebuilt.o
ifeq ($(CONFIG_TCC_VPU_DRV),m)
vpu_lib-y += vpu_export.o
endif
else
vpu_lib-y += vpu_library.o
endif
