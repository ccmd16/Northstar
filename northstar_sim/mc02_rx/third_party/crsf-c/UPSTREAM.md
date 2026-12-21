# crsf-c 来源

来自 [karimelkheshen/crsf-c](https://github.com/karimelkheshen/crsf-c/tree/74432ffcac266cd5567737ff4a8098f0b93653c5)，采用 [MIT 许可](LICENSE)。固定提交为 `74432ffcac266cd5567737ff4a8098f0b93653c5`。下载时逐文件核对 Git blob，原始文件保持不变。

| 文件 | Git blob |
|---|---|
| crsf.h | `ebd678fec74997fa7c4d40ee7b09c2262b041cc5` |
| crsf.c | `d2b7023d100f3f5b9f890a76f14286975eded56c` |
| crsf_parser.h | `e83ad1c967589c59d8508e484c85f01e28650f37` |
| LICENSE | `af38e52527564399c4baa2db3cded446c2672ed1` |
| README.md | `a9de8fab7cd9c679fb448fe324dfa15571d9ee1a` |

[接收适配](../../rx/ns_elrs.c) 使用 crsf_crc8、crsf_parse_payload_channels、crsf_parse_payload_link_stats。为记录帧长错误、CRC 错误、串口异常与丢包后重新同步，分帧由适配层处理，未使用上游可选的 crsf_parser.h。编译时由链接器删除未使用的封包函数。[链接检查](../../cmake/verify-rx.cmake) 拒绝包含发送、构包或底盘控制入口的镜像。
