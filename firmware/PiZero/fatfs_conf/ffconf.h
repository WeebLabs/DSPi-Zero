// FatFs configuration for card_store.c. FatFs itself (R0.15) comes with TinyUSB, whose own ffconf.h sits
// beside ff.c, so CMakeLists.txt copies the sources into the build directory next to this one.
#define FFCONF_DEF          80286
#define FF_FS_READONLY      0
#define FF_FS_MINIMIZE      0
#define FF_USE_FIND         0
#define FF_USE_MKFS         FATFS_TEST_MKFS     // only tests/mkcard.c makes file systems
#define FF_USE_FASTSEEK     1       // the cluster map of the settings file
#define FF_USE_EXPAND       1
#define FF_USE_CHMOD        0
#define FF_USE_LABEL        0
#define FF_USE_FORWARD      0
#define FF_USE_STRFUNC      0
#define FF_PRINT_LLI        0
#define FF_PRINT_FLOAT      0
#define FF_STRF_ENCODE      0
#define FF_CODE_PAGE        437
#define FF_USE_LFN          1       // macOS writes long entries, which a rename must take along
#define FF_MAX_LFN          255
#define FF_LFN_UNICODE      0
#define FF_LFN_BUF          255
#define FF_SFN_BUF          12
#define FF_FS_RPATH         0
#define FF_VOLUMES          1
#define FF_STR_VOLUME_ID    0
#define FF_MULTI_PARTITION  0
#define FF_MIN_SS           512
#define FF_MAX_SS           512
#define FF_LBA64            0
#define FF_MIN_GPT          0x10000000
#define FF_USE_TRIM         0
#define FF_FS_TINY          0
#define FF_FS_EXFAT         0
#define FF_FS_NORTC         1
#define FF_NORTC_MON        1
#define FF_NORTC_MDAY       1
#define FF_NORTC_YEAR       2027
#define FF_FS_NOFSINFO      0
#define FF_FS_LOCK          0
#define FF_FS_REENTRANT     0
#define FF_FS_TIMEOUT       1000

#ifndef FATFS_TEST_MKFS
#define FATFS_TEST_MKFS     0
#endif
