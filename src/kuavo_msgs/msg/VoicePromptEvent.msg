# 头显语音播报事件（机器人 -> Quest 单向，经 /quest3/voice_prompt 发布）
#
# 机器人只负责发事件码，Quest 端按 voice_code 映射本地音频/TTS。
# protobuf 侧对应 robot_state.proto 的 VoicePromptCommand；event_seq 由机器人
# 侧 VoicePromptSlot 独占维护，不进本消息。
uint32 voice_code   # 语音事件码（0 = 不播报；有效区间 100~108 / 201~205 / 301~308）
uint32 priority     # 0=状态切换，1=操作失败，2=停止/异常/恢复
bool interrupt      # true = 立即打断当前播报并清空待播队列
uint32 ttl_ms       # 有效期 (ms)，默认 2000，接收端本地计时
string reason       # 事件标签（仅用于日志排查）
