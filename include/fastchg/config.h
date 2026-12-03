/**
 * @file config.h
 * @brief Compile-time configuration, profile presets, MCU selection, automatic
 *        feature cascade, and static assertions for stm32-fastchg-lib v1.0.0.
 */
#ifndef FASTCHG_CONFIG_H
#define FASTCHG_CONFIG_H

#ifdef __cplusplus
extern "C" {
#endif

#define FASTCHG_VERSION_MAJOR       1
#define FASTCHG_VERSION_MINOR       0
#define FASTCHG_VERSION_PATCH       0
#define FASTCHG_VERSION_HEX         0x010000u
#define FASTCHG_VERSION_STRING      "1.0.0"

#ifndef FASTCHG_UNUSED
#  define FASTCHG_UNUSED(x)         ((void)(x))
#endif

/* ISO C99 compile-time static assertion */
#define FASTCHG_STATIC_ASSERT(cond, name) \
    typedef char fastchg_static_assert_##name[(cond) ? 1 : -1]

/* Profile selection: MINIMAL / STANDARD / FULL (defaults to FULL if none set) */
#if !defined(FASTCHG_PROFILE_MINIMAL)  && \
    !defined(FASTCHG_PROFILE_STANDARD) && \
    !defined(FASTCHG_PROFILE_FULL)
#  define FASTCHG_PROFILE_FULL      1
#endif

#if defined(FASTCHG_PROFILE_MINIMAL)
#  ifndef FASTCHG_ENABLE_PD
#    define FASTCHG_ENABLE_PD               1
#  endif
#  ifndef FASTCHG_ENABLE_PD_SOURCE
#    define FASTCHG_ENABLE_PD_SOURCE        0
#  endif
#  ifndef FASTCHG_ENABLE_PD_DRP
#    define FASTCHG_ENABLE_PD_DRP           0
#  endif
#  ifndef FASTCHG_ENABLE_PD_EPR
#    define FASTCHG_ENABLE_PD_EPR           0
#  endif
#  ifndef FASTCHG_ENABLE_PD_PPS_AVS
#    define FASTCHG_ENABLE_PD_PPS_AVS       (FASTCHG_ENABLE_PD ? 1 : 0)
#  endif
#  ifndef FASTCHG_ENABLE_PD_EXT_MSGS
#    define FASTCHG_ENABLE_PD_EXT_MSGS      0
#  endif
#  ifndef FASTCHG_ENABLE_PD_SVDM
#    define FASTCHG_ENABLE_PD_SVDM          0
#  endif
#  ifndef FASTCHG_ENABLE_DPDM
#    define FASTCHG_ENABLE_DPDM             0
#  endif
#  ifndef FASTCHG_ENABLE_UFCS
#    define FASTCHG_ENABLE_UFCS             0
#  endif
#  ifndef FASTCHG_ENABLE_UFCS_SOURCE
#    define FASTCHG_ENABLE_UFCS_SOURCE      0
#  endif
#  ifndef FASTCHG_ENABLE_XIAOMI
#    define FASTCHG_ENABLE_XIAOMI           0
#  endif
#  ifndef FASTCHG_ENABLE_VOOC
#    define FASTCHG_ENABLE_VOOC             0
#  endif
#  ifndef FASTCHG_ENABLE_VIVO
#    define FASTCHG_ENABLE_VIVO             0
#  endif
#  ifndef FASTCHG_ENABLE_SCP
#    define FASTCHG_ENABLE_SCP              0
#  endif
#  ifndef FASTCHG_ENABLE_MOTO
#    define FASTCHG_ENABLE_MOTO             0
#  endif
#  ifndef FASTCHG_ENABLE_VENDOR_SOURCE
#    define FASTCHG_ENABLE_VENDOR_SOURCE    0
#  endif
#  ifndef FASTCHG_ENABLE_MULTIPORT
#    define FASTCHG_ENABLE_MULTIPORT        0
#  endif
#else /* STANDARD or FULL */
#  ifndef FASTCHG_ENABLE_PD
#    define FASTCHG_ENABLE_PD               1
#  endif
#  ifndef FASTCHG_ENABLE_PD_SOURCE
#    define FASTCHG_ENABLE_PD_SOURCE        (FASTCHG_ENABLE_PD ? 1 : 0)
#  endif
#  ifndef FASTCHG_ENABLE_PD_DRP
#    define FASTCHG_ENABLE_PD_DRP           (FASTCHG_ENABLE_PD ? 1 : 0)
#  endif
#  ifndef FASTCHG_ENABLE_PD_PPS_AVS
#    define FASTCHG_ENABLE_PD_PPS_AVS       (FASTCHG_ENABLE_PD ? 1 : 0)
#  endif
#  ifndef FASTCHG_ENABLE_PD_EPR
#    define FASTCHG_ENABLE_PD_EPR           ((FASTCHG_ENABLE_PD && FASTCHG_ENABLE_PD_PPS_AVS) ? 1 : 0)
#  endif
#  ifndef FASTCHG_ENABLE_PD_EXT_MSGS
#    define FASTCHG_ENABLE_PD_EXT_MSGS      (FASTCHG_ENABLE_PD ? 1 : 0)
#  endif
#  ifndef FASTCHG_ENABLE_PD_SVDM
#    define FASTCHG_ENABLE_PD_SVDM          (FASTCHG_ENABLE_PD ? 1 : 0)
#  endif
#  ifndef FASTCHG_ENABLE_DPDM
#    define FASTCHG_ENABLE_DPDM             1
#  endif
#  ifndef FASTCHG_ENABLE_UFCS
#    define FASTCHG_ENABLE_UFCS             (FASTCHG_ENABLE_DPDM ? 1 : 0)
#  endif
#  ifndef FASTCHG_ENABLE_UFCS_SOURCE
#    if defined(FASTCHG_PROFILE_FULL)
#      define FASTCHG_ENABLE_UFCS_SOURCE    (FASTCHG_ENABLE_UFCS ? 1 : 0)
#    else
#      define FASTCHG_ENABLE_UFCS_SOURCE    0
#    endif
#  endif
#  ifndef FASTCHG_ENABLE_XIAOMI
#    if defined(FASTCHG_ENABLE_CRYPTO) && !FASTCHG_ENABLE_CRYPTO
#      define FASTCHG_ENABLE_XIAOMI         0
#    else
#      define FASTCHG_ENABLE_XIAOMI         (FASTCHG_ENABLE_PD ? 1 : 0)
#    endif
#  endif
#  ifndef FASTCHG_ENABLE_VOOC
#    define FASTCHG_ENABLE_VOOC             1
#  endif
#  ifndef FASTCHG_ENABLE_VIVO
#    define FASTCHG_ENABLE_VIVO             1
#  endif
#  ifndef FASTCHG_ENABLE_SCP
#    define FASTCHG_ENABLE_SCP              1
#  endif
#  ifndef FASTCHG_ENABLE_MOTO
#    if defined(FASTCHG_ENABLE_CRYPTO) && !FASTCHG_ENABLE_CRYPTO
#      define FASTCHG_ENABLE_MOTO           0
#    else
#      define FASTCHG_ENABLE_MOTO           (FASTCHG_ENABLE_PD ? 1 : 0)
#    endif
#  endif
#  ifndef FASTCHG_ENABLE_VENDOR_SOURCE
#    if defined(FASTCHG_PROFILE_FULL)
#      define FASTCHG_ENABLE_VENDOR_SOURCE  1
#    else
#      define FASTCHG_ENABLE_VENDOR_SOURCE  0
#    endif
#  endif
#  ifndef FASTCHG_ENABLE_MULTIPORT
#    define FASTCHG_ENABLE_MULTIPORT        1
#  endif
#endif

/* Automatic cryptographic primitive gating (0 B overhead in minimal builds) */
#ifndef FASTCHG_ENABLE_CRYPTO
#  if FASTCHG_ENABLE_UFCS || FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_VOOC || \
      FASTCHG_ENABLE_VIVO || FASTCHG_ENABLE_SCP    || FASTCHG_ENABLE_MOTO
#    define FASTCHG_ENABLE_CRYPTO   1
#  else
#    define FASTCHG_ENABLE_CRYPTO   0
#  endif
#endif

/* Auto-detect any of the 7 STM32 UCPD silicon families */
#if defined(STM32G0) || defined(STM32G0B1xx) || defined(STM32G0C1xx) || \
    defined(STM32G071xx) || defined(STM32G081xx)
#  ifndef FASTCHG_STM32_SERIES_G0
#    define FASTCHG_STM32_SERIES_G0   1
#  endif
#  define FASTCHG_TARGET_STM32        1
#elif defined(STM32G4) || defined(STM32G474xx) || defined(STM32G431xx) || \
      defined(STM32G491xx)
#  ifndef FASTCHG_STM32_SERIES_G4
#    define FASTCHG_STM32_SERIES_G4   1
#  endif
#  define FASTCHG_TARGET_STM32        1
#elif defined(STM32L5) || defined(STM32L552xx) || defined(STM32L562xx)
#  ifndef FASTCHG_STM32_SERIES_L5
#    define FASTCHG_STM32_SERIES_L5   1
#  endif
#  define FASTCHG_TARGET_STM32        1
#elif defined(STM32U5) || defined(STM32U575xx) || defined(STM32U585xx) || \
      defined(STM32U5A5xx) || defined(STM32U5G9xx)
#  ifndef FASTCHG_STM32_SERIES_U5
#    define FASTCHG_STM32_SERIES_U5   1
#  endif
#  define FASTCHG_TARGET_STM32        1
#elif defined(STM32H5) || defined(STM32H503xx) || defined(STM32H523xx) || \
      defined(STM32H533xx) || defined(STM32H563xx) || defined(STM32H573xx)
#  ifndef FASTCHG_STM32_SERIES_H5
#    define FASTCHG_STM32_SERIES_H5   1
#  endif
#  define FASTCHG_TARGET_STM32        1
#elif defined(STM32H7RS) || defined(STM32H7R3xx) || defined(STM32H7S3xx) || \
      defined(STM32H7R7xx) || defined(STM32H7S7xx)
#  ifndef FASTCHG_STM32_SERIES_H7RS
#    define FASTCHG_STM32_SERIES_H7RS 1
#  endif
#  define FASTCHG_TARGET_STM32        1
#elif defined(STM32N6) || defined(STM32N647xx) || defined(STM32N657xx)
#  ifndef FASTCHG_STM32_SERIES_N6
#    define FASTCHG_STM32_SERIES_N6   1
#  endif
#  define FASTCHG_TARGET_STM32        1
#endif

/* Hardware accelerator toggles */
#ifndef FASTCHG_USE_HW_CRC
#  ifdef FASTCHG_TARGET_STM32
#    define FASTCHG_USE_HW_CRC      1
#  else
#    define FASTCHG_USE_HW_CRC      0
#  endif
#endif

#ifndef FASTCHG_USE_HW_CRYPTO
#  ifdef FASTCHG_TARGET_STM32
#    define FASTCHG_USE_HW_CRYPTO   1
#  else
#    define FASTCHG_USE_HW_CRYPTO   0
#  endif
#endif

#ifndef FASTCHG_USE_HW_CORDIC
#  ifdef FASTCHG_TARGET_STM32
#    define FASTCHG_USE_HW_CORDIC   1
#  else
#    define FASTCHG_USE_HW_CORDIC   0
#  endif
#endif

/* Tunable capacity bounds */
#ifndef FASTCHG_MAX_PORTS
#  define FASTCHG_MAX_PORTS         8u
#endif

#ifndef FASTCHG_MAX_PDOS
#  define FASTCHG_MAX_PDOS          11u
#endif

#ifndef FASTCHG_PD_EXT_MAX_LEN
#  define FASTCHG_PD_EXT_MAX_LEN    260u
#endif

/* Explicit conflict checks */
#if (FASTCHG_ENABLE_XIAOMI || FASTCHG_ENABLE_MOTO) && !FASTCHG_ENABLE_PD
#  error "Xiaomi UVDM and Motorola TurboPower require FASTCHG_ENABLE_PD == 1"
#endif

#if FASTCHG_ENABLE_PD_EPR && !FASTCHG_ENABLE_PD_PPS_AVS
#  error "USB-PD EPR requires FASTCHG_ENABLE_PD_PPS_AVS == 1 for AVS support"
#endif

FASTCHG_STATIC_ASSERT(FASTCHG_MAX_PORTS >= 1u && FASTCHG_MAX_PORTS <= 8u,
                      valid_max_ports);
FASTCHG_STATIC_ASSERT(FASTCHG_MAX_PDOS >= 7u && FASTCHG_MAX_PDOS <= 14u,
                      valid_max_pdos);

#ifdef __cplusplus
}
#endif

#endif /* FASTCHG_CONFIG_H */
