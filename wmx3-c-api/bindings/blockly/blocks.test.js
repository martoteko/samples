import test from 'node:test'
import assert from 'node:assert/strict'
import {execFileSync} from 'node:child_process'
import * as B from 'blockly'
import {install, examples, generate} from './blocks.js'

install(B)
function load(data) {
  const ws = new B.Workspace()
  B.serialization.workspaces.load(structuredClone(data), ws)
  return ws
}
for (const [name, state] of Object.entries(examples)) {
  test(name + ' survives JSON roundtrip and compiles', () => {
    const workspace = load(state)
    const source = generate(workspace)
    assert.equal(source, generate(load(B.serialization.workspaces.save(workspace))))
    execFileSync('python3', ['-c', 'import sys; compile(sys.stdin.read(), "wmx.py", "exec")'], {input:source})
    assert.doesNotMatch(source, /allow_hardware/)
    if (name === 'status') assert.doesNotMatch(source, /set_servo|start_communication/)
  })
}
test('edited axis reaches the Python servo scope', () => {
  const ws = load(examples.motion)
  ws.getBlocksByType('wmx_servo')[0].setFieldValue(3, 'AXIS')
  assert.match(generate(ws), /axis = 3/)
})
test('reject missing setup or detached blocks', () => {
  const ws = load(examples.motion)
  ws.getBlocksByType('wmx_profile')[0].dispose(true)
  assert.throws(() => generate(ws), /速度設定/)
  ws.newBlock('wmx_home')
  assert.throws(() => generate(ws), /接続/)
})
