#ifndef STRUCT_TYPEDEF_H
#define STRUCT_TYPEDEF_H


typedef signed char int8_t;
typedef signed short int int16_t;
// typedef signed int int32_t;
typedef signed long long int64_t;

/* exact-width unsigned integer types */
typedef unsigned char uint8_t;
typedef unsigned short int uint16_t;
// typedef unsigned int uint32_t;
typedef unsigned long long uint64_t;
typedef unsigned char bool_t;
typedef float fp32;
typedef double fp64;

/* 角度/弧度换算：全工程统一一份，避免各文件各写一遍 */
#ifndef DEG2RAD
#define DEG2RAD (3.14159265f / 180.0f)
#endif
#ifndef RAD2DEG
#define RAD2DEG (180.0f / 3.14159265f)
#endif


#endif