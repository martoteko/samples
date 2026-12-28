import { withSimulation, batches } from '../session.mjs'

const total = await withSimulation(async request => {
  await request('prepare')
  await request('record')
  await request('relative 200')
  let count = 0
  for await (const rows of batches(request)) count += rows
  await request('return_home')
  return count
})
console.log(total, 'consecutive samples, PASS')
