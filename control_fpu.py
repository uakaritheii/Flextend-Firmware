# PlatformIO extra script for [env:control_bench] only (control.ini, 2026-11-25).
# build_flags reach the compiler but not the linker, so the link picked the soft-float libraries and failed
# ("uses VFP register arguments, firmware.elf does not"). Same flags on the link (and assembler) step.
Import("env")

FPU_FLAGS = ["-mfloat-abi=hard", "-mfpu=fpv4-sp-d16"]
env.Append(LINKFLAGS=FPU_FLAGS, ASFLAGS=FPU_FLAGS, ASPPFLAGS=FPU_FLAGS)
