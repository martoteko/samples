import koffi from 'koffi'

const lib = koffi.load(process.platform === 'win32' ? 'wmx3c.dll' : 'libwmx3c.so.1')
const u = 'uint32_t', i = 'int32_t', f = 'double', b = 'uint8_t', p = 'void *'
const motion = { 指令位置: f, 実位置: f, 指令速度: f, 実速度: f, 動作状態: i, 詳細状態: i }
export const engine = layout({ 周期: 'int64_t', 周期ミリ秒: f, エンジン状態: i, 非常停止: u })
export const axis = layout({
  ...motion, アンプ異常番号: i, サーボ: u, サーボオフライン: u, アンプ異常: u,
  追従誤差異常: u, エンコーダ差分超過: u, 原点状態: i, 原点エラー: i, 原点復帰完了: u,
  位置決め完了: u, 指令分配終了: u, 位置設定済: u, 動作完了: u, 一時停止中: u
})
export const sample = layout({ 周期: 'int64_t', ...motion })
export const profile = layout({ 速度: f, 加速度: f, 減速度: f })
const prof = koffi.pointer(profile.type)
const signatures = {
  error_message: [i, p, u], open: ['str', u, u, koffi.out('void **')], close: [p],
  start_communication: [p, u], stop_communication: [p, u],
  get_status: [p, p, p, u, p], get_axis_status: [p, u, p],
  set_servo: [p, u, u, u], clear_axis_alarm: [p, u], clear_amp_alarm: [p, u],
  home: [p, u], move_absolute: [p, u, f, prof], move_relative: [p, u, f, prof],
  jog: [p, u, prof], pause: [p, u], resume: [p, u], stop: [p, u], wait: [p, u, u],
  read_input_bit: [p, u, u, p], read_output_bit: [p, u, u, p],
  write_output_bit: [p, u, u, b], read_input_byte: [p, u, p],
  read_output_byte: [p, u, p], write_output_byte: [p, u, b],
  log_start: [p, u, u], log_read: [p, p, u, p, p], log_stop: [p], log_close: [p]
}
export const api = { abi_version: lib.func('wmx3c_abi_version', u, []) }
if (api.abi_version() !== 1) throw Error('WMX3 C ABI v1 が必要です')
for (const [name, args] of Object.entries(signatures)) {
  api[name] = lib.func('wmx3c_' + name, i, args)
}

// Koffi requires C identifiers. Keep Japanese keys at the plugin boundary.
function layout(fields) {
  const keys = Object.keys(fields)
  const encode = obj => Object.fromEntries(keys.map((key, n) => ['f' + n, obj[key]]))
  const type = koffi.struct(encode(fields))
  const size = koffi.sizeof(type)
  function read(buffer, index = 0) {
    const obj = koffi.decode(buffer, size * index, type)
    return Object.fromEntries(keys.map((key, n) => [key, obj['f' + n]]))
  }
  return { type, size, encode, read }
}
