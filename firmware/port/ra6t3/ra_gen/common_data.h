/* AdaptiveGrip FPB-RA6T3: common (board level) FSP instances. */
#ifndef COMMON_DATA_H_
#define COMMON_DATA_H_

#include <stdint.h>
#include "bsp_api.h"
#include "r_ioport.h"
#include "bsp_pin_cfg.h"

FSP_HEADER

extern const ioport_cfg_t g_bsp_pin_cfg;
extern ioport_instance_ctrl_t g_ioport_ctrl;
extern const ioport_instance_t g_ioport;

void g_common_init(void);

FSP_FOOTER

#endif /* COMMON_DATA_H_ */
