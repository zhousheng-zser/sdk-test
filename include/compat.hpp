#pragma once

// Directives for imports and exports are platform-specific not compiler-specific,
// so use WIN32 instead of _MSC_VER here to make it behave correctly and expectedly.
#ifdef _WIN32
#define IMPORT __declspec(dllimport)
#define EXPORT __declspec(dllexport)
#else
#define IMPORT
#define EXPORT __attribute__((visibility("default")))
#endif

#define CONDITIONAL_COMMA_1       ,
#define CONDITIONAL_COMMA_IMPL(x) CONDITIONAL_COMMA_##x
#define CONDITIONAL_COMMA(x)      CONDITIONAL_COMMA_IMPL(x)

#define SELECT_THIRD_ARGUMENT(a, b, c, ...) c
#define CONDITIONAL(condition, consequent, alternate) \
    SELECT_THIRD_ARGUMENT(CONDITIONAL_COMMA(condition), consequent, alternate)
#define API(x) CONDITIONAL(IS_##x##_IMPL, IMPORT, EXPORT)

#if __cplusplus >= 202002L
#define HAS_CXX20 1
#else
#define HAS_CXX20 0
#endif

#if defined(__GUNC__) || defined(__clang__)
#define KEEP_ALIVE __attribute__((used))
#else
#define KEEP_ALIVE
#endif
