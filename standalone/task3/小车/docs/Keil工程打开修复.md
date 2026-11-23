# Keil 工程打开修复

故障：Keil 5.41 的 Project → Open Project 读取桌面 `MDK-ARM/Task three.uvprojx` 时提示 `Cannot read project file`，工程树为空。此前的ARMCC命令行构建只证明源码能编译，未覆盖uVision工程读取。

原因：工程模板不符合本机uVision原生格式，缺少ARMCC5的`pArmCC`选择，存在不完整RTE组件配置，CPU内存描述使用地址范围而非起始地址/大小，且空汇编参数含空白字符。

修复：以本机uVision5.41保存的STM32F407VGTx工程为基础，保留原36个源码条目、C/汇编参数、目标名及输出名；使用原生编译器选择、合法CPU描述、干净的空参数和显式`task3.sct`链接脚本。CMSIS/HAL直接使用工程内源码，不依赖不完整RTE组件。

回归：`tests/verify-keil-project.ps1`在原始文件上失败，在修复文件上通过；`build.ps1`及`tests/run-tests.ps1`在运行前执行该检查。Keil的已安装XSD与其5.41自身保存格式存在差异，因此还必须实际打开并构建工程，不能只依靠通用XML解析或XSD检查。

实际窗口验证：修复文件能载入，标题与工程树显示`Task three`，编译器选择为ARMCC5.06 update7。最终完整构建结果见交付的`keil-native-build.log`。

此次修改仅涉及工程元数据和验证脚本，小车连续慢转、观察姿态与视觉对位源码保持不变。原工程文件在工作区`analysis/task3-keil-open-fix/`留有备份。

最终Keil窗口完整Rebuild：0 Error(s)、0 Warning(s)，生成HEX；Code=18824、RO=1256、RW=124、ZI=11060字节。

