# SPDX-License-Identifier: GPL-2.0-only
obj-$(CONFIG_MOBICORE_DRIVER) += mcDrvModule.o
mcDrvModule-y := ops.o mem.o pm.o main.o

ccflags-y += -DNDEBUG -include $(src)/build_tag.h
ccflags-y += -I$(src)/platforms/EXYNOS_5420_STD -I$(src)/public
