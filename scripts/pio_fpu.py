# Bật FPU của Cortex-M4F (STM32F411) cho mọi file: code dự án, HAL, CMSIS, và cả bước liên kết (chọn libc / libm
# bản hard-float). Thiếu cờ ở bước liên kết thì ld báo "uses VFP register arguments, firmware.elf does not".
# Dùng trong platformio.ini: extra_scripts = pre:scripts/pio_fpu.py
Import("env")  # noqa: F821  (SCons)

FPU = ["-mfpu=fpv4-sp-d16", "-mfloat-abi=hard"]
env.Append(CCFLAGS=FPU, ASFLAGS=FPU, LINKFLAGS=FPU)  # noqa: F821
