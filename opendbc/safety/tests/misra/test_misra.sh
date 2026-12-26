#!/usr/bin/env bash
set -e

# Checks the safety code for MISRA C:2025 violations with misrable, and runs cppcheck's generic checks.
#
# misrable comes from PATH: no release checks C:2025 yet, so it has to be built from source.
# Release 0.2.0 checks C:2012 and fails here, on the two deviations below.
#
# Scope: main.c includes all of the safety code (safety.h and ignition.h). Both builds, release and ALLOW_DEBUG,
# are checked with the compiler flags that change how panda's firmware build translates it (Dir 1.1).
# external_api.txt lists what panda's firmware and the tests use, so the checks see the whole system.
# misrable checks every rule, six of them only in part: 1.5, 2.1, 2.2, 9.7 (atomic objects, there are none), 14.3 and
# 17.11. `misrable -list-rules` shows what they leave open. Directives:
#   * 1.2, 2.1, 4.3, 4.5, 4.6, 4.10 and 4.12 are checked by misrable, and 4.4, 4.8, 4.9, 4.11 and 4.15 in part.
#     It checks 5.1 to 5.3 for <threads.h> only, which isn't used here. For interrupts see the execution model below.
#   * 4.1 isn't checked by itself: Rules 1.3, 12.2 and 18.1 report each operation that isn't shown to be safe.
#   * 4.2: there is no assembly, Dir 1.2 would report it.
#   * 4.7 is checked for library functions only, but Rule 17.7 reports every discarded result. The (void) casts in
#     safety.h discard errors that are handled already: safety_redundancy_check sets the fault itself, and
#     set_safety_hooks returns copy A's status.
#   * 4.13 isn't checked: each entry point in safety.h that enters with safety_enter leaves with safety_exit.
#   * 4.14 isn't checked by itself: CAN messages are the only external input; the RX checks validate them (length,
#     checksum, counter, quality flag, timing) before a safety mode uses one, and the rules treat their contents as
#     any value.
#   * 1.1 and 3.1 are about the development process, and not checked.
#
# Deviations, each documented where it is suppressed:
#   * Dir 1.2 (advisory) in can.h: CANPacket_t needs __attribute__((packed, aligned(4))) for panda's packet layout.
#     Risk: none in practice, gcc and clang are the only compilers that build the safety code and both support it.
#   * Rule 8.9 (advisory) in safety.h: safety_hook_registry stays at file scope, next to the hooks it lists.
#     Risk: none, it's a const table.
#
# Rules 2.1, 2.2 and 14.3 (unreachable code, dead code and invariant conditions) need runtime values that a static
# check can't always know. misrable reports what it can prove, and the safety tests cover the rest: they must reach
# every line and branch of the ALLOW_DEBUG build (tests/test.sh), and mutation testing (tests/mutation.py) shows
# that each operator changes what the tests observe.
# TODO: the same coverage for the release build, and mutants that delete statements and operands.
#
# Rule 1.3 (undefined behavior) assumes the execution model in declarations.h: the entry points never run
# concurrently or re-enter one another, and only they write the safety state. The entry points check the first part
# at runtime: a call that breaks it changes nothing and sets safety_redundancy_fault, see declarations.h.

DIR="$( cd "$( dirname "${BASH_SOURCE[0]}" )" >/dev/null 2>&1 && pwd )"
cd $DIR

source ../../../../setup.sh

cd ${OPENDBC_ROOT:-$BASEDIR}

# panda's firmware flags that change the translation, see `misrable -help`
PANDA_CFLAGS="-mcpu=cortex-m7 -mthumb -mlittle-endian -mhard-float -mfpu=fpv5-d16 -std=gnu11 -fsingle-precision-constant"

misrable -I . --inline-suppr --external-api opendbc/safety/tests/misra/external_api.txt \
         --config= --config=-DALLOW_DEBUG $PANDA_CFLAGS opendbc/safety/tests/misra/main.c

# cppcheck checks only the configuration given with -D, so each build gets its own run
for config in "" -DALLOW_DEBUG; do
  cppcheck --enable=all --check-level=exhaustive --safety --inline-suppr --error-exitcode=1 --quiet \
           --platform=arm32-wchar_t4 --std=c11 -D__GNUC__=9 $config -I . --suppress=missingIncludeSystem \
           --suppress=checkersReport opendbc/safety/tests/misra/main.c
done
