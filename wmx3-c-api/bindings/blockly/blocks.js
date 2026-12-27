const number = (name, value, min = -1000000, max = 1000000) =>
  ({ type: 'field_number', name, value, min, max, precision: 1 })
const axis = number('AXIS', 1, 0, 127)
const address = number('ADDRESS', 0, 0, 65535)
const bit = number('BIT', 2, 0, 7)
const ms = number('MS', 100, 1, 5000)
const body = check => ({ type: 'input_statement', name: 'BODY', check })
const session = '接続・状態', motion = '軸操作', io = '入出力', log = 'ログ'
export const colors = { [session]: '#2563af', [motion]: '#087e73', [io]: '#915023', [log]: '#7251a6' }

// A block's parent scope determines both its socket and its Python resources.
const specs = {
  simulation: [session, null, 'Simulation に接続 %1', body('Device')],
  info: [session, 'Device', 'ABI 版と待機エラーの説明を表示'],
  status: [session, ['Device', 'Online', 'Servo'], '軸 %1 の実位置を表示', axis],
  online: [session, 'Device', '通信中 %1', body('Online')],
  clear: [motion, 'Online', '軸 %1 の軸・アンプ異常を解除', axis],
  servo: [motion, 'Online', '軸 %1 のサーボオン中 %2', axis, body('Servo')],
  home: [motion, 'Servo', '原点復帰して完了を待つ'],
  profile: [motion, 'Servo', '速度 %1 加速度 %2 減速度 %3', number('V', 1000, 1),
    number('A', 10000, 1), number('D', 10000, 1)],
  relative: [motion, 'Servo', '距離 %1 だけ相対移動して待つ', number('X', 200)],
  absolute: [motion, 'Servo', '位置 %1 へ絶対移動して待つ', number('X', 0)],
  jog: [motion, 'Servo', '速度 %1 で %2 ms ジョグして停止', number('V', -200), {...ms, value: 30}],
  resume: [motion, 'Servo', '原点へ戻る途中で %1 ms 一時停止して再開', ms],
  record: [log, 'Servo', '距離 %1 の相対移動をチャンネル %2 に記録', number('X', 200), number('CHANNEL', 0, 0, 255)],
  input: [io, 'Online', '入力バイト %1 とビット %2 を照合', address, bit],
  output: [io, 'Online', '出力バイト %1 を一時変更し、最後に復元 %2', address, body('Output')],
  byte: [io, 'Output', 'バイトに %1 を書く', number('VALUE', 64, 0, 255)],
  switch: [io, 'Output', 'ビット %1 を %2', bit,
    {type:'field_dropdown', name:'ON', options:[['オン','1'],['オフ','0']]}],
  verify: [io, 'Output', '出力が %1 であることをビット %2 と照合', number('VALUE', 68, 0, 255), bit]
}

export function install(B) {
  B.common.defineBlocksWithJsonArray(Object.entries(specs).map(([id, [group, scope, message0, ...args0]]) => ({
    type: 'wmx_' + id, message0, args0, colour: colors[group],
    ...(scope ? { previousStatement: scope, nextStatement: scope } : {})
  })))
  return {kind:'categoryToolbox', contents: Object.entries(colors).map(([name, colour]) => ({
    kind:'category', name, colour, contents: Object.keys(specs)
      .filter(id => specs[id][0] === name)
      .map(id => ({kind:'block', type:'wmx_' + id}))
  }))}
}

function chain(...items) {
  return items.reduceRight((next, item) => {
    const [id, children] = typeof item === 'string' ? [item] : item
    const block = { type:'wmx_' + id }
    if (children) block.inputs = { BODY: {block:children} }
    if (next) block.next = {block:next}
    return block
  }, null)
}
const root = children => ({blocks:{languageVersion:0, blocks:[
  {...chain(['simulation', children]), x:38, y:32}
]}})
export const examples = {
  status: root(chain('info', 'status')),
  motion: root(chain('status', ['online', chain(['servo', chain('home', 'profile', 'relative', 'absolute')])])),
  all_apis: root(chain('info', 'status', ['online', chain('input',
    ['output', chain('byte', 'switch', 'verify')], 'clear',
    ['servo', chain('home', 'profile', 'record', 'jog', 'resume')])]))
}

const indent = s => s.split('\n').map(line => '    ' + line).join('\n')
export function generate(workspace) {
  const roots = workspace.getTopBlocks(false)
  if (roots.length !== 1 || roots[0].type !== 'wmx_simulation')
    throw Error('接続ブロックを1つ置き、すべてのブロックをつないでください')
  const lines = ['# WMX3 Simulation only', 'import sys', 'from time import monotonic, sleep', 'import wmx3c as wmx', '']
  function sequence(parent, scope) {
    const result = []
    let profile = false, homed = false
    for (let b = parent.getInputTargetBlock('BODY'); b; b = b.getNextBlock()) {
      const id = b.type.slice(4)
      const spec = specs[id]
      if (!spec || ![spec[1]].flat().includes(scope) || !b.isEnabled()) throw Error('接続位置を確認してください')
      // Never interpolate arbitrary workspace strings into executable code.
      const f = {}
      for (const arg of spec.slice(3)) {
        if (arg.type === 'input_statement') continue
        const n = Number(b.getFieldValue(arg.name))
        if (!Number.isSafeInteger(n) || n < (arg.min ?? 0) || n > (arg.max ?? 1)) throw Error('数値の範囲を確認してください')
        f[arg.name] = n
      }
      if (['relative','absolute','record','resume','jog'].includes(id) && !(profile && homed))
        throw Error('移動の前に原点復帰と速度設定をつないでください')
      const add = s => result.push(s)
      switch (id) {
        case 'info': add('print(wmx.abi_version(), wmx.error_message(wmx.WAIT_TIMEOUT))'); break
        case 'status': add(`print("Axis ${f.AXIS}", dev.get_axis_status(${f.AXIS}).actual_position)`); break
        case 'online': add(`if dev.get_status()[0].engine_state == wmx.ENGINE_COMMUNICATING:
    raise RuntimeError("Simulation already communicating")
try:
    dev.start_communication()
    state, _ = dev.get_status()
    if state.engine_state != wmx.ENGINE_COMMUNICATING or state.emergency_stop:
        raise RuntimeError("Communication not ready")
${indent(sequence(b, 'Online'))}
finally:
    dev.stop_communication()`); break
        case 'clear': add(`dev.clear_axis_alarm(${f.AXIS})
dev.clear_amp_alarm(${f.AXIS})`); break
        case 'servo': add(`axis = ${f.AXIS}
state, axes = dev.get_status([axis])
if state.emergency_stop or axes[0].servo_on or axes[0].op_state != wmx.AXIS_IDLE:
    raise RuntimeError("Expected idle axis with servo off")
try:
    dev.set_servo(axis, True)
    until(lambda s: s.servo_on and not s.amp_alarm)
${indent(sequence(b, 'Servo'))}
except BaseException:
    dev.stop(axis)
    dev.wait(axis)
    raise
finally:
    dev.set_servo(axis, False)`); break
        case 'home':
          homed = true
          add(`dev.home(axis)
dev.wait(axis)
origin = until(lambda s: s.home_done and not s.home_error and s.op_state == wmx.AXIS_IDLE).command_position`); break
        case 'profile':
          profile = true
          add(`speed = wmx.Profile(velocity=${f.V}, acceleration=${f.A}, deceleration=${f.D})`); break
        case 'relative': case 'absolute':
          add(`dev.move_${id}(axis, ${f.X}, speed)
dev.wait(axis)`); break
        case 'jog':
          if (!f.V) throw Error('ジョグ速度は0以外にしてください')
          add(`dev.jog(axis, wmx.Profile(${f.V}, speed.acceleration, speed.deceleration))
sleep(${f.MS} / 1000)
dev.stop(axis)
dev.wait(axis)`); break
        case 'resume': add(`dev.move_absolute(axis, origin, speed)
sleep(0.005)
dev.pause(axis)
until(lambda s: s.motion_paused and s.command_velocity == 0)
sleep(${f.MS} / 1000)
dev.resume(axis)
dev.wait(axis)
until(lambda s: abs(s.command_position - origin) < 1e-6)`); break
        case 'input': add(`if dev.read_input_bit(${f.ADDRESS}, ${f.BIT}) != bool(dev.read_input_byte(${f.ADDRESS}) & (1 << ${f.BIT})):
    raise RuntimeError("Input mismatch")`); break
        case 'output': add(`address = ${f.ADDRESS}
saved = dev.read_output_byte(address)
try:
${indent(sequence(b, 'Output'))}
finally:
    dev.write_output_byte(address, saved)`); break
        case 'byte': add(`dev.write_output_byte(address, ${f.VALUE})`); break
        case 'switch': add(`dev.write_output_bit(address, ${f.BIT}, ${f.ON ? 'True' : 'False'})`); break
        case 'verify': add(`for _ in range(200):
    sleep(0.005)
    if dev.read_output_byte(address) == ${f.VALUE} and dev.read_output_bit(address, ${f.BIT}) == bool(${f.VALUE} & (1 << ${f.BIT})):
        break
else:
    raise RuntimeError("Output mismatch")`); break
        case 'record': add(`previous = None
total = 0
start = dev.get_axis_status(axis).command_position
with dev.recording(channel=${f.CHANNEL}, axis=axis) as log:
    dev.move_relative(axis, ${f.X}, speed)
    deadline = monotonic() + 5
    while True:
        idle = dev.wait_for_idle(axis, timeout_ms=20)
        if idle:
            log.stop()
        for batch in log.batches():
            if monotonic() >= deadline:
                raise TimeoutError("Log drain")
            for sample in batch:
                if previous is not None and sample.cycle != previous + 1:
                    raise RuntimeError("Missing cycle")
                previous = sample.cycle
                total += 1
        if idle:
            break
        if monotonic() >= deadline:
            raise TimeoutError("Motion")
if not total:
    raise RuntimeError("Empty log")
until(lambda s: abs(s.command_position - (start + ${f.X})) < 1e-6)
print(total, "consecutive samples")`); break
        default: throw Error('未対応のブロックです')
      }
    }
    if (!result.length) throw Error('空の枠に操作を追加してください')
    return result.join('\n')
  }
  const body = sequence(roots[0], 'Device')
  if (body.includes('until(')) lines.push(`
def until(predicate):
    deadline = monotonic() + 1
    while monotonic() < deadline:
        sleep(0.005)
        status = dev.get_axis_status(axis)
        if predicate(status):
            return status
    raise TimeoutError("Axis status")
`)
  lines.push('with wmx.Device(sys.argv[1]) as dev:', indent(body), 'print("PASS")', '')
  return lines.join('\n')
}
