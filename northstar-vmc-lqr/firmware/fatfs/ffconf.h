/*---------------------------------------------------------------------------/
/  FatFs Functional Configurations (bare-metal STM32H723 / northstar-vmc-lqr)
/---------------------------------------------------------------------------*/

#ifndef _FFCONF_DEFINED
#define _FFCONF_DEFINED

#define FFCONF_DEF 86604 /* Matches ff.c / ff.h R0.13c */

/* Function Configurations: full read/write + directory listing */
#define FF_FS_READONLY   0
#define FF_FS_MINIMIZE   0
#define FF_USE_STRFUNC   0
#define FF_USE_FIND      0
#define FF_USE_MKFS      0
#define FF_USE_FASTSEEK  0
#define FF_USE_EXPAND    0
#define FF_USE_CHMOD     0
#define FF_USE_LABEL     0
#define FF_USE_FORWARD   0

/* Locale and Namespace Configurations */
#define FF_CODE_PAGE     437
#define FF_USE_LFN       1 /* Static LFN buffer (allows exFAT without heap) */
#define FF_MAX_LFN       64
#define FF_LFN_UNICODE   2 /* UTF-8 */
#define FF_LFN_BUF       64
#define FF_SFN_BUF       12
#define FF_STRF_ENCODE   0
#define FF_FS_RPATH      0

/* Drive/Volume Configurations */
#define FF_VOLUMES         1
#define FF_STR_VOLUME_ID   0
#define FF_VOLUME_STRS     "SD"
#define FF_MULTI_PARTITION 0
#define FF_MIN_SS          512
#define FF_MAX_SS          512
#define FF_USE_TRIM        0
#define FF_FS_NOFSINFO     0

/* System Configurations */
#define FF_FS_TINY       1
#define FF_FS_EXFAT      1 /* Supports FAT12/FAT16/FAT32 + exFAT TF cards */
#define FF_FS_NORTC      0
#define FF_NORTC_MON     1
#define FF_NORTC_MDAY    1
#define FF_NORTC_YEAR    2027
#define FF_FS_LOCK       0
#define FF_FS_REENTRANT  0

#endif /* _FFCONF_DEFINED */
