# 手机称重应用

这是一个基于Android加速度传感器的手机称重应用。用户可以将手机平放在桌面上，通过校准后放置物品进行称重。

## 功能特点

- 利用手机内置的加速度传感器进行重量测量
- 校准功能：确保测量准确性
- 去皮功能：可以扣除容器重量
- 振动反馈：提供操作反馈
- 简洁易用的用户界面

## 使用方法

1. 将手机平放在桌面上
2. 点击"校准"按钮进行校准
3. 校准完成后，将要称重的物品放在手机上
4. 应用会显示物品的重量
5. 如需去皮，点击"去皮"按钮

## 技术原理

本应用利用Android设备的加速度传感器来检测物品放置时的压力变化。通过以下步骤实现称重：

1. **校准阶段**：在空载状态下收集传感器数据，建立基准值
2. **测量阶段**：检测传感器数据相对于基准值的变化
3. **重量计算**：根据传感器数据变化计算物品重量
4. **去皮功能**：记录当前重量作为皮重，后续测量自动扣除

## 注意事项

- 由于使用加速度传感器进行间接测量，精度有限
- 建议用于轻量级物品的称重（几克到几百克）
- 使用时请确保手机稳定放置
- 测量结果仅供参考，不适合需要高精度的场景

## 构建说明

### 环境要求

- Android Studio Arctic Fox或更高版本
- Android SDK API 21或更高版本
- Gradle 7.5或更高版本

### 构建步骤

1. 在Android Studio中打开项目
2. 等待Gradle同步完成
3. 连接Android设备或启动模拟器
4. 点击运行按钮构建并安装应用

### 生成APK

1. 在Android Studio中，选择 Build -> Generate Signed Bundle / APK
2. 选择 APK
3. 选择或创建密钥库
4. 选择发布版本
5. 完成构建过程

## 项目结构

```
app/
├── build.gradle           # 应用模块构建配置
├── src/main/
│   ├── AndroidManifest.xml # 应用清单文件
│   ├── java/
│   │   └── com/example/weightscale/
│   │       └── MainActivity.java # 主活动
│   └── res/
│       ├── layout/
│       │   └── activity_main.xml # 主界面布局
│       └── values/
│           └── strings.xml # 字符串资源
build.gradle                # 项目构建配置
gradle.properties          # Gradle属性
settings.gradle            # 项目设置
```

## 技术栈

- 编程语言：Java
- UI框架：Android原生
- 传感器：Android Sensor Framework
- 构建工具：Gradle

## 许可证

本项目仅供学习和研究使用。