################################################################################
# MRS Version: 1.9.1
# 自动生成的文件。不要编辑！
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_adc.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_delay.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_dvp.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_encoder.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_exti.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_flash.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_gpio.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_iic.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_pit.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_pwm.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_soft_iic.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_soft_spi.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_spi.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_timer.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_uart.c \
D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_usb_cdc.c 

OBJS += \
./zf_driver/zf_driver_adc.o \
./zf_driver/zf_driver_delay.o \
./zf_driver/zf_driver_dvp.o \
./zf_driver/zf_driver_encoder.o \
./zf_driver/zf_driver_exti.o \
./zf_driver/zf_driver_flash.o \
./zf_driver/zf_driver_gpio.o \
./zf_driver/zf_driver_iic.o \
./zf_driver/zf_driver_pit.o \
./zf_driver/zf_driver_pwm.o \
./zf_driver/zf_driver_soft_iic.o \
./zf_driver/zf_driver_soft_spi.o \
./zf_driver/zf_driver_spi.o \
./zf_driver/zf_driver_timer.o \
./zf_driver/zf_driver_uart.o \
./zf_driver/zf_driver_usb_cdc.o 

C_DEPS += \
./zf_driver/zf_driver_adc.d \
./zf_driver/zf_driver_delay.d \
./zf_driver/zf_driver_dvp.d \
./zf_driver/zf_driver_encoder.d \
./zf_driver/zf_driver_exti.d \
./zf_driver/zf_driver_flash.d \
./zf_driver/zf_driver_gpio.d \
./zf_driver/zf_driver_iic.d \
./zf_driver/zf_driver_pit.d \
./zf_driver/zf_driver_pwm.d \
./zf_driver/zf_driver_soft_iic.d \
./zf_driver/zf_driver_soft_spi.d \
./zf_driver/zf_driver_spi.d \
./zf_driver/zf_driver_timer.d \
./zf_driver/zf_driver_uart.d \
./zf_driver/zf_driver_usb_cdc.d 


# Each subdirectory must supply rules for building sources it contributes
zf_driver/zf_driver_adc.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_adc.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_delay.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_delay.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_dvp.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_dvp.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_encoder.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_encoder.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_exti.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_exti.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_flash.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_flash.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_gpio.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_gpio.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_iic.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_iic.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_pit.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_pit.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_pwm.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_pwm.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_soft_iic.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_soft_iic.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_soft_spi.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_soft_spi.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_spi.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_spi.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_timer.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_timer.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_uart.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_uart.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
zf_driver/zf_driver_usb_cdc.o: D:/MRS/project/summer/v3_修改引脚/libraries/zf_driver/zf_driver_usb_cdc.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\v3_修改引脚\Libraries\doc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_components" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Core" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Ld" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\v3_修改引脚\libraries\sdk\Startup" -I"D:\MRS\project\summer\v3_修改引脚\v3\user\inc" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_common" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_device" -I"D:\MRS\project\summer\v3_修改引脚\v3\code" -I"D:\MRS\project\summer\v3_修改引脚\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@

