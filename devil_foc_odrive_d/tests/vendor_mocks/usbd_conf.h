#ifndef TEST_USBD_CONF_H
#define TEST_USBD_CONF_H
#include <stdint.h>
#include <stddef.h>
#include <string.h>
#define USBD_MAX_NUM_INTERFACES 1U
#define USBD_MAX_NUM_CONFIGURATION 1U
#define USBD_MAX_STR_DESC_SIZ 512U
#define USBD_LPM_ENABLED 0U
#define USBD_SELF_POWERED 1U
#define USBD_DEBUG_LEVEL 0U
#define USBD_CLASS_USER_STRING_DESC 1U
#define __ALIGN_BEGIN
#define __ALIGN_END
#define __PACKED __attribute__((packed))
#define __IO volatile
#define __STATIC_INLINE static inline
#define UNUSED(x) ((void)(x))
#endif
