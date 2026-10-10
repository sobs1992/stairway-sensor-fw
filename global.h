#pragma once

#include <stdint.h>
#include <stdio.h>
#include <stdbool.h>

#define printf(...)

typedef enum {
    ERR_SUCCESS = 0,
    ERR_FAIL = 0x80000001,
    ERR_PARAM_INVALID = 0x80000002,
    ERR_PARAM_IS_NULL = 0x80000003,
    ERR_ALREADY_INITED = 0x80000004,
    ERR_NEED_INIT = 0x80000005,
    ERR_OPEN_FILE = 0x80000006,
    ERR_MEM_ALLOC_FAIL = 0x80000007,
} ErrCode;

#define ARRAY_SIZE(array) (sizeof(array) / sizeof(array[0]))

#define RETURN_IF_ERROR(expr)                                                                                          \
    do {                                                                                                               \
        ErrCode _err = (expr);                                                                                         \
        if (_err != ERR_SUCCESS) {                                                                                     \
            printf("%s %d ErrCode: 0x%x\n", FILE_ID, __LINE__, _err);                                                  \
            return _err;                                                                                               \
        }                                                                                                              \
    } while (0)

#define RETURN_IF_ERROR_(expr)                                                                                         \
    do {                                                                                                               \
        ErrCode _err = (expr);                                                                                         \
        if (_err != ERR_SUCCESS) {                                                                                     \
            return _err;                                                                                               \
        }                                                                                                              \
    } while (0)

#define RETURN_IF_COND(cond, err_code)                                                                                 \
    do {                                                                                                               \
        if (cond) {                                                                                                    \
            printf("%s %d ErrCode: 0x%x\n", FILE_ID, __LINE__, err_code);                                              \
            return err_code;                                                                                           \
        }                                                                                                              \
    } while (0)

#define RETURN_IF_COND_(cond, err_code)                                                                                \
    do {                                                                                                               \
        if (cond) {                                                                                                    \
            return err_code;                                                                                           \
        }                                                                                                              \
    } while (0)

#define TO_EXIT_IF_ERROR(expr)                                                                                         \
    do {                                                                                                               \
        err = (expr);                                                                                                  \
        if (err != ERR_SUCCESS) {                                                                                      \
            printf("%s %d ErrCode: 0x%x\n", FILE_ID, __LINE__, err);                                                   \
            goto EXIT;                                                                                                 \
        }                                                                                                              \
    } while (0)

#define TO_EXIT_IF_ERROR_(expr)                                                                                        \
    do {                                                                                                               \
        err = (expr);                                                                                                  \
        if (err != ERR_SUCCESS) {                                                                                      \
            goto EXIT;                                                                                                 \
        }                                                                                                              \
    } while (0)

#define TO_EXIT_IF_COND(cond, err_code)                                                                                \
    do {                                                                                                               \
        if (cond) {                                                                                                    \
            printf("%s %d ErrCode: 0x%x\n", FILE_ID, __LINE__, err_code);                                              \
            err = err_code;                                                                                            \
            goto EXIT;                                                                                                 \
        }                                                                                                              \
    } while (0)

#define TO_EXIT_IF_COND_(cond, err_code)                                                                               \
    do {                                                                                                               \
        if (cond) {                                                                                                    \
            err = err_code;                                                                                            \
            goto EXIT;                                                                                                 \
        }                                                                                                              \
    } while (0)

// BREAK_* macros can't be wrapped in do-while: break must leave the caller's loop
#define BREAK_IF_ERROR(expr)                                                                                           \
    if ((err = (expr)) != ERR_SUCCESS) {                                                                               \
        printf("%s %d ErrCode: 0x%x\n", FILE_ID, __LINE__, err);                                                       \
        break;                                                                                                         \
    }

#define BREAK_IF_ERROR_(expr)                                                                                          \
    if ((err = (expr)) != ERR_SUCCESS) {                                                                               \
        break;                                                                                                         \
    }

#define BREAK_IF_COND(cond, err_code)                                                                                  \
    if (cond) {                                                                                                        \
        printf("%s %d ErrCode: 0x%x\n", FILE_ID, __LINE__, err_code);                                                  \
        err = err_code;                                                                                                \
        break;                                                                                                         \
    }

#define BREAK_IF_COND_(cond, err_code)                                                                                 \
    if (cond) {                                                                                                        \
        err = err_code;                                                                                                \
        break;                                                                                                         \
    }
