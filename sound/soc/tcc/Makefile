# TCC Platform Support
ifdef CONFIG_SND_SOC_TCC_PCM_V10
snd-soc-tcc-pcm-objs := tcc-pcm-v10.o tcc-pcm-v10-sub1.o tcc-pcm-v10-sub2.o tcc-pcm-v10-sub3.o tcc/tca_tcchwcontrol_v10.o
endif

snd-soc-tcc-i2s-objs := tcc-i2s.o
snd-soc-tcc-spdif-objs := tcc-spdif.o
snd-soc-tcc-cdif-objs := tcc-cdif.o

obj-$(CONFIG_SND_SOC_TCC) += snd-soc-tcc-pcm.o snd-soc-tcc-i2s.o snd-soc-tcc-spdif.o snd-soc-tcc-cdif.o

# TCC Machine Support
snd-soc-daudio-board-fm1288-objs := daudio_board_fm1288.o

obj-$(CONFIG_SND_SOC_DAUDIO_BOARD) += snd-soc-daudio-board-fm1288.o
