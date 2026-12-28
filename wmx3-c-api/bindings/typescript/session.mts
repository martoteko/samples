import type { Request } from '../javascript/session.mjs'
export { withSimulation } from '../javascript/session.mjs'

export type Wait = { kind: 'idle' } | { kind: 'timeout', ms: 20 }

export async function wait(request: Request): Promise<Wait> {
  const code = await request('poll')
  if (code === 0) return { kind: 'idle' }
  if (code === 1) return { kind: 'timeout', ms: 20 }
  throw new Error('Unexpected wait result')
}

export async function drain(request: Request, deadline: number): Promise<number> {
  let total = 0
  while (performance.now() < deadline) {
    const n = await request('drain')
    if (n === 0) return total
    total += n
  }
  throw new Error('Recording timeout')
}
