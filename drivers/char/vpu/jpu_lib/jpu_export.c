#include <linux/module.h>

extern int tcc_jpu_dec(int op, int *handle, void *param1, void *param2);
EXPORT_SYMBOL(tcc_jpu_dec);

extern int tcc_jpu_enc(int op, int *handle, void *param1, void *param2);
EXPORT_SYMBOL(tcc_jpu_enc);

MODULE_DESCRIPTION("Telechips TCC897x JPU library");
MODULE_LICENSE("Proprietary");
