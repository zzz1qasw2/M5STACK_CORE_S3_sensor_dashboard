# 历史代码备份

这个目录保存调试过程中**被破坏或被替换的** `main.cpp` 旧版本,**只作历史参考**。

**不要使用这里的代码**——它们代表我们开发过程中遇到 bug 的中间状态。当前可工作的代码在 `../src/main.cpp`。

## 文件

- `main.cpp.bak`     — 早期版本,触摸检测和 IMU 偏移还在手写阶段
- `main.cpp.bad`     — sed 全局替换后产生 `static LGFX_Sprite frame(&frame);` 自引用的损坏版本
- `main.cpp.broken`  — sprite 创建时机错误导致 app 启动崩溃的版本

当前可工作的版本是 V1.0,带 PSRAM sprite 双缓冲、ADI 风格水平仪、tilt-compensated compass、8 字校准、log-scale bars。
