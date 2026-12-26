import { test } from 'node:test'
import assert from 'node:assert/strict'
import { readFileSync } from 'node:fs'
import { api, profile, engine, axis, sample } from './ffi.mjs'
import plugin from './plugin_wmx3c.mjs'

const run = (name, ...args) => plugin['WMX' + name].fn(...args, {})

test('ABI v1 declarations match wmx3c.h', () => {
  const header = readFileSync(new URL('../../../include/wmx3c.h', import.meta.url), 'utf8')
  const names = [...header.matchAll(/WMX3C_CALL wmx3c_(\w+)\(/g)].map(m => m[1])
  assert.deepEqual(Object.keys(api).sort(), names.sort())
  assert.equal(run('版取得'), 1)
  assert.deepEqual([profile, engine, axis, sample].map(s => s.size), [24, 24, 96, 48])
  assert.ok(run('エラー取得', 65616).length)
})

test('reject invalid values before conversion by Koffi', () => {
  assert.throws(() => run('接続', 'abc\0def'), /SDK/)
  assert.throws(() => run('出力バイト設定', 0, 256), RangeError)
  assert.throws(() => run('サーボ設定', 1, 2), RangeError)
  assert.throws(() => run('状態取得', [-1]), RangeError)
  assert.throws(() => run('絶対移動', 1, Infinity, {}), TypeError)
  assert.throws(() => run('ジョグ', 1, { 速度: -10 }), TypeError)
  assert.throws(() => run('記録取得', 0), RangeError)
  assert.throws(() => run('通信開始'), /未接続/)
  assert.equal(run('切断'), 0)
})

test('timeout is distinct from native failure and close consumes on error', t => {
  t.mock.method(api, 'open', (path, flags, timeout, out) => {
    assert.equal(flags, 0)
    out[0] = 1n
    return 0
  })
  t.mock.method(api, 'wait', () => 65616)
  t.mock.method(api, 'close', () => -3)
  run('接続', '/mock')
  assert.throws(() => run('接続', '/mock'), /接続済/)
  assert.equal(run('完了待機', 1, 20), 0)
  assert.throws(() => run('切断'), { code: -3 })
  assert.equal(run('切断'), 0)
})

test('Japanese servo commands preserve axis IDs and set the correct flag', t => {
  t.mock.method(api, 'open', (_path, _flags, _timeout, out) => {
    out[0] = 1n
    return 0
  })
  t.mock.method(api, 'close', () => 0)
  const servo = t.mock.method(api, 'set_servo', () => 0)
  run('接続', '/mock')
  try {
    plugin.サーボオン.fn(plugin.軸1.value)
    plugin.サーボオフ.fn(plugin.軸1.value)
    run('サーボ設定', plugin.軸0.value, 1)
    assert.deepEqual(servo.mock.calls.map(c => c.arguments.slice(1)), [
      [1, 1, 5000], [1, 0, 5000], [0, 1, 5000]
    ])
  } finally {
    run('切断')
  }
})
