import assert from 'node:assert/strict'
import { batches } from './session.mjs'

const calls = []
const replies = [1, 10, 0, 0, 0, 4, 0]
const counts = []
for await (const n of batches(async command => {
  calls.push(command)
  return replies.shift()
})) counts.push(n)
assert.deepEqual(counts, [10, 4])
assert.deepEqual(calls, ['poll', 'drain', 'drain', 'poll', 'stop_log', 'drain', 'drain'])

await assert.rejects(async () => {
  await batches(async () => { throw new Error('wait failed') }).next()
}, /wait failed/)
