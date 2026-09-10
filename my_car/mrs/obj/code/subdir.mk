################################################################################
# MRS Version: 1.9.1
# 自动生成的文件。不要编辑！
################################################################################

# Add inputs and outputs from these tool invocations to the build variables 
C_SRCS += \
D:/MRS/project/summer/三轮/my_car/code/General_algorithm.c \
D:/MRS/project/summer/三轮/my_car/code/Motion\ Control.c \
D:/MRS/project/summer/三轮/my_car/code/Scene_optimization_algorithm.c \
D:/MRS/project/summer/三轮/my_car/code/config.c \
D:/MRS/project/summer/三轮/my_car/code/flash.c \
D:/MRS/project/summer/三轮/my_car/code/imu_calculate.c \
D:/MRS/project/summer/三轮/my_car/code/menu.c \
D:/MRS/project/summer/三轮/my_car/code/motor.c \
D:/MRS/project/summer/三轮/my_car/code/my_buzzer.c \
D:/MRS/project/summer/三轮/my_car/code/my_menu_demo.c \
D:/MRS/project/summer/三轮/my_car/code/my_sd_card.c \
D:/MRS/project/summer/三轮/my_car/code/pid.c \
D:/MRS/project/summer/三轮/my_car/code/roundabout.c \
D:/MRS/project/summer/三轮/my_car/code/sd_record.c 

OBJS += \
./code/General_algorithm.o \
./code/Motion\ Control.o \
./code/Scene_optimization_algorithm.o \
./code/config.o \
./code/flash.o \
./code/imu_calculate.o \
./code/menu.o \
./code/motor.o \
./code/my_buzzer.o \
./code/my_menu_demo.o \
./code/my_sd_card.o \
./code/pid.o \
./code/roundabout.o \
./code/sd_record.o 

C_DEPS += \
./code/General_algorithm.d \
./code/Motion\ Control.d \
./code/Scene_optimization_algorithm.d \
./code/config.d \
./code/flash.d \
./code/imu_calculate.d \
./code/menu.d \
./code/motor.d \
./code/my_buzzer.d \
./code/my_menu_demo.d \
./code/my_sd_card.d \
./code/pid.d \
./code/roundabout.d \
./code/sd_record.d 


# Each subdirectory must supply rules for building sources it contributes
code/General_algorithm.o: D:/MRS/project/summer/三轮/my_car/code/General_algorithm.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
code/Motion\ Control.o: D:/MRS/project/summer/三轮/my_car/code/Motion\ Control.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"code/Motion Control.d" -MT"code/Motion\ Control.d" -c -o "$@" "$<"
	@	@
code/Scene_optimization_algorithm.o: D:/MRS/project/summer/三轮/my_car/code/Scene_optimization_algorithm.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
code/config.o: D:/MRS/project/summer/三轮/my_car/code/config.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
code/flash.o: D:/MRS/project/summer/三轮/my_car/code/flash.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
code/imu_calculate.o: D:/MRS/project/summer/三轮/my_car/code/imu_calculate.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
code/menu.o: D:/MRS/project/summer/三轮/my_car/code/menu.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
code/motor.o: D:/MRS/project/summer/三轮/my_car/code/motor.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
code/my_buzzer.o: D:/MRS/project/summer/三轮/my_car/code/my_buzzer.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
code/my_menu_demo.o: D:/MRS/project/summer/三轮/my_car/code/my_menu_demo.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
code/my_sd_card.o: D:/MRS/project/summer/三轮/my_car/code/my_sd_card.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
code/pid.o: D:/MRS/project/summer/三轮/my_car/code/pid.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
code/roundabout.o: D:/MRS/project/summer/三轮/my_car/code/roundabout.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@
code/sd_record.o: D:/MRS/project/summer/三轮/my_car/code/sd_record.c
	@	@	riscv-none-embed-gcc -march=rv32imafc -mabi=ilp32f -msmall-data-limit=8 -mno-save-restore -O0 -fmessage-length=0 -fsigned-char -ffunction-sections -fdata-sections -fno-common -pedantic -Wunused -Wuninitialized -Wall  -g -I"D:\MRS\project\summer\三轮\Libraries\doc" -I"D:\MRS\project\summer\三轮\libraries\zf_components" -I"D:\MRS\project\summer\三轮\libraries\sdk\Core" -I"D:\MRS\project\summer\三轮\libraries\sdk\Ld" -I"D:\MRS\project\summer\三轮\libraries\sdk\Peripheral" -I"D:\MRS\project\summer\三轮\libraries\sdk\Startup" -I"D:\MRS\project\summer\三轮\my_car\user\inc" -I"D:\MRS\project\summer\三轮\libraries\zf_common" -I"D:\MRS\project\summer\三轮\libraries\zf_device" -I"D:\MRS\project\summer\三轮\my_car\code" -I"D:\MRS\project\summer\三轮\libraries\zf_driver" -std=gnu11 -MMD -MP -MF"$(@:%.o=%.d)" -MT"$(@)" -c -o "$@" "$<"
	@	@

