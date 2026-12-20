#ifndef __OTA_INSTALLER_H
#define __OTA_INSTALLER_H
#include <stdint.h>
/* 0=no pending image; 1=installed and verified; 2=installation error (stay in Bootloader). */
uint8_t OTA_InstallIfPending(void);
#endif
