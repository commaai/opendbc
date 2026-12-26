#!/usr/bin/env bash
set -e

# Checks the safety code for MISRA C:2025 violations with misrable, and runs cppcheck's generic checks.
# There are no deviations, and nothing is suppressed.
#
# misrable comes from PATH: no release checks C:2025 yet, so it has to be built from source.
# `misrable -list-rules` shows what it checks, and what it leaves open.
#
# main.c includes all of the safety code, and external_api.txt lists what panda's firmware and the tests use of it.
# Unreachable and dead code and invariant conditions depend on runtime values that a static check can't always know.
# There the safety tests help: they reach every line and branch (test.sh), and see each mutated operator (mutation.py).

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"
cd $DIR

source ../../../../setup.sh

cd ${OPENDBC_ROOT:-$BASEDIR}

# panda's firmware flags that change the translation, see `misrable -help`
PANDA_CFLAGS="-mcpu=cortex-m7 -mthumb -mlittle-endian -mhard-float -mfpu=fpv5-d16 -std=gnu11 -fsingle-precision-constant"

misrable -I . --external-api opendbc/safety/tests/misra/external_api.txt \
         --config= --config=-DALLOW_DEBUG $PANDA_CFLAGS opendbc/safety/tests/misra/main.c

# cppcheck does not provide __has_include_next, which is used by Clang's stdint.h
# cppcheck does not provide Clang's feature/module builtins used by stddef.h
# (including Apple Clang's resource headers).
COMMON_DEFINES="-D__GNUC__=9 -D__has_include_next(x)=0 -D__has_feature(x)=0 -D__building_module(x)=0 -D__has_extension(x)=0 -D__has_builtin(x)=0 -D__has_attribute(x)=0"

# cppcheck checks only the configuration given with -D, so each build gets its own run
for config in "" -DALLOW_DEBUG; do
  cppcheck --enable=all --check-level=exhaustive --safety --error-exitcode=1 --quiet \
           --platform=arm32-wchar_t4 --std=c11 $COMMON_DEFINES $config \
           -I . -I "$(cc -print-file-name=include)" --suppress=checkersReport opendbc/safety/tests/misra/main.c
done
