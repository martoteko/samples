import { spawn } from 'node:child_process'
import { createInterface } from 'node:readline'
import { fileURLToPath } from 'node:url'
import { once } from 'node:events'

const port = fileURLToPath(new URL('../sim-session/build/port', import.meta.url))

export async function withSimulation(run) {
  const child = spawn(port, [], { stdio: ['pipe', 'pipe', 'inherit'] })
  // EOF is also a cleanup request if the consumer exits early.
  const exited = once(child, 'close').catch(error => [error])
  child.stdin.on('error', () => child.stdin.destroy())
  const lines = createInterface({ input: child.stdout })[Symbol.asyncIterator]()
  let busy = false
  async function request(command) {
    if (busy || child.stdin.destroyed || /[\r\n]/.test(command))
      throw new Error('Invalid or concurrent request')
    busy = true
    try {
      child.stdin.write(command + '\n')
      const { value, done } = await lines.next()
      if (done || !/^-?\d+$/.test(value)) throw new Error('Session disconnected')
      const result = Number(value)
      if (result < 0) throw new Error(command + ' failed: ' + result)
      return result
    } finally {
      busy = false
    }
  }
  const errors = []
  let result
  try {
    await request('open')
    result = await run(request)
  } catch (error) {
    errors.push(error)
  }
  child.stdin.end()
  const [status] = await exited
  if (status !== 0) errors.push(new Error('Session cleanup failed: ' + status))
  // Keep the first failure visible when cleanup fails too.
  if (errors.length > 1) throw new AggregateError(errors, errors.map(String).join('; '))
  if (errors.length) throw errors[0]
  return result
}

export async function* batches(request) {
  const deadline = performance.now() + 10_000
  let idle
  do {
    idle = (await request('poll')) === 0
    if (idle) await request('stop_log')
    while (true) {
      if (performance.now() >= deadline) throw new Error('Recording timeout')
      const rows = await request('drain')
      if (!rows) break
      yield rows
    }
  } while (!idle)
}
