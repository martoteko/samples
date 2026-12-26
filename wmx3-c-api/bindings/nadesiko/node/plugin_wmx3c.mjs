import { api, engine, axis, sample, profile } from './ffi.mjs'

const plugin = {
  meta: { type: 'const', value: {
    pluginName: 'plugin_wmx3c', description: 'WMX3 C ABI v1', pluginVersion: '1.0.0',
    nakoRuntime: ['cnako'], nakoVersion: '3.8.13'
  } }
}
export default plugin

// Drop cnako3's trailing runtime argument. All native calls are synchronous.
function command(name, particles, fn) {
  const josi = particles.map(p => [p])
  plugin['WMX' + name] = { type: 'func', josi, fn: (...args) => fn(...args.slice(0, josi.length)) }
}
function integer(n, max = 0xffffffff, min = 0) {
  if (!Number.isInteger(n) || n < min || n > max) throw RangeError('整数の範囲外: ' + n)
  return n
}
function finite(n) {
  if (!Number.isFinite(n)) throw TypeError('有限の数値が必要です')
  return n
}
function speed(p) {
  for (const key of ['速度', '加速度', '減速度']) finite(p[key])
  return profile.encode(p)
}
function message(code) {
  const buf = Buffer.alloc(256)
  const rc = api.error_message(integer(code, 2147483647, -2147483648), buf, buf.length)
  return rc ? '不明なエラー' : buf.toString('utf8', 0, buf.indexOf(0))
}
function check(code) {
  if (code) throw Object.assign(Error('WMX3 (' + code + ') ' + message(code)), { code })
  return 1
}

let device = null
function connected() {
  if (!device) throw Error('WMX未接続')
  return device
}
function call(name, ...args) {
  return check(api[name](connected(), ...args))
}
function close() {
  if (!device) return 0
  const ptr = device
  device = null // close consumes the pointer even on failure
  return check(api.close(ptr))
}
command('版取得', [], api.abi_version)
command('エラー取得', ['の'], message)
command('場所取得', [], () => process.env.WMX3_ROOT || '/opt/wmx3')
command('接続', ['で'], path => {
  if (device) throw Error('WMX接続済み')
  if (typeof path !== 'string' || !path || path.includes('\0')) throw Error('SDKパスが不正です')
  const out = [null]
  check(api.open(path, 0, 5000, out))
  device = out[0]
  return 1
})
command('切断', [], close)
command('通信開始', [], () => call('start_communication', 5000))
command('通信停止', [], () => call('stop_communication', 5000))
command('状態取得', ['の'], axes => {
  if (!Array.isArray(axes)) throw TypeError('軸番号の配列が必要です')
  const ids = Uint32Array.from(axes, n => integer(n))
  const status = Buffer.alloc(engine.size)
  const states = Buffer.alloc(axis.size * ids.length)
  call('get_status', status, ids.length ? ids : null, ids.length, ids.length ? states : null)
  return { ...engine.read(status), 軸: axes.map((_, i) => axis.read(states, i)) }
})
command('軸状態取得', ['の'], n => {
  const buf = Buffer.alloc(axis.size)
  call('get_axis_status', integer(n), buf)
  return axis.read(buf)
})
function setServo(n, on) {
  return call('set_servo', integer(n), integer(on, 1), 5000)
}
command('サーボ設定', ['を', 'に'], setServo)
for (const [name, op] of Object.entries({
  軸異常解除: 'clear_axis_alarm', アンプ異常解除: 'clear_amp_alarm', 原点復帰: 'home',
  一時停止: 'pause', 再開: 'resume', 停止: 'stop'
})) command(name, ['を'], n => call(op, integer(n)))

command('絶対移動', ['を', 'へ', 'で'], (n, x, p) => call('move_absolute', integer(n), finite(x), speed(p)))
command('相対移動', ['を', 'だけ', 'で'], (n, x, p) => call('move_relative', integer(n), finite(x), speed(p)))
command('ジョグ', ['を', 'で'], (n, p) => call('jog', integer(n), speed(p)))
command('完了待機', ['を', 'まで'], (n, ms) => {
  const rc = api.wait(connected(), integer(n), integer(ms, 0xfffffffe, 1))
  return rc === 65616 ? 0 : check(rc)
})

for (const [name, op] of [['入力', 'input'], ['出力', 'output']]) {
  command(name + 'バイト取得', ['の'], address => {
    const out = Buffer.alloc(1)
    call('read_' + op + '_byte', integer(address), out)
    return out[0]
  })
  command(name + 'ビット取得', ['の', 'を'], (address, bit) => {
    const out = Buffer.alloc(1)
    call('read_' + op + '_bit', integer(address), integer(bit, 7), out)
    return out[0]
  })
}
command('出力バイト設定', ['を', 'に'], (a, v) => call('write_output_byte', integer(a), integer(v, 255)))
command('出力ビット設定', ['の', 'を', 'に'], (a, bit, v) =>
  call('write_output_bit', integer(a), integer(bit, 7), integer(v, 1)))
command('記録開始', ['を', 'で'], (n, channel) => call('log_start', integer(channel), integer(n)))
command('記録停止', [], () => call('log_stop'))
command('記録終了', [], () => call('log_close'))
command('記録取得', ['まで'], capacity => {
  integer(capacity, 65536, 1)
  const buf = Buffer.alloc(sample.size * capacity)
  const count = new Uint32Array(1), overflow = new Uint32Array(1)
  call('log_read', buf, capacity, count, overflow)
  return { 超過: overflow[0], 件数: count[0],
    記録: Array.from({ length: count[0] }, (_, i) => sample.read(buf, i)) }
})

// Axis numbers are zero-based WMX3 IDs, not ordinal numbers.
for (let id = 0; id < 128; id++) {
  plugin['軸' + id] = { type: 'const', value: id }
}
for (const [name, on] of [['サーボオン', 1], ['サーボオフ', 0]]) {
  plugin[name] = { type: 'func', josi: [['を']], fn: n => setServo(n, on) }
}
for (const name of ['原点復帰', '相対移動', '絶対移動', 'ジョグ', '軸異常解除', 'アンプ異常解除']) {
  plugin[name] = plugin['WMX' + name]
}
