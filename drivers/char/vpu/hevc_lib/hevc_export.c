#include <linux/module.h>

extern int tcc_hevc_dec(int op, int *handle, void *param1, void *param2);
EXPORT_SYMBOL(tcc_hevc_dec);

MODULE_DESCRIPTION("Telechips TCC897x HEVC library");
MODULE_LICENSE("Proprietary");
