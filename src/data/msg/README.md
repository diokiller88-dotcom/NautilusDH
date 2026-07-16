# msg 预留接口

此目录用于未来的 `.msg` 文件，当前没有定义自定义消息。

添加消息后，还必须把文件名加入上一级 `CMakeLists.txt` 的
`data_message_files`，并根据消息引用的标准类型补充 `find_package`、
`rosidl_generate_interfaces(... DEPENDENCIES ...)` 和 `package.xml` 依赖。

完整步骤见 [`../README.md`](../README.md#4-如何增加自定义消息)。
