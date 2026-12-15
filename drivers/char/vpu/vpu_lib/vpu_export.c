#include <linux/module.h>

extern int tcc_vpu_dec(int op, int *handle, void *param1, void *param2);
EXPORT_SYMBOL(tcc_vpu_dec);

MODULE_DESCRIPTION("Telechips TCC897x VPU library");
MODULE_LICENSE("Proprietary");
