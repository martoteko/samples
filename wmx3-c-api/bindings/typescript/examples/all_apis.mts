import { withSimulation, wait, drain } from '../session.mts'

const total = await withSimulation(async request => {
  await request('prepare')
  await request('record')
  await request('relative 200')
  const deadline = performance.now() + 10_000
  let count = 0
  while (true) {
    const result = await wait(request)
    switch (result.kind) {
      case 'timeout':
        count += await drain(request, deadline)
        break
      case 'idle':
        await request('stop_log')
        count += await drain(request, deadline)
        await request('return_home')
        return count
      default:
        throw new Error(String(result satisfies never))
    }
  }
})
console.log(total, 'consecutive samples, PASS')
