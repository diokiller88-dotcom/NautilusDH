# occmap 地图目录

此目录用于保存 `map` 包产生的 PGM 占据地图。

默认运行时输出位于安装空间：

```bash
echo "$(ros2 pkg prefix data)/share/data/occmap/map.pgm"
```

PGM 不携带分辨率和世界坐标原点；使用 `planner` 时需要在
`planner/config/planner.yaml` 中设置匹配的 `resolution`、`origin_x`、
`origin_y` 和 `origin_yaw`。

如果需要把生成结果长期保存在源码中，请将 PGM 复制到本目录后重新构建 `data`。
