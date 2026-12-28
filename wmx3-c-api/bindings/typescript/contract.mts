import { wait, type Wait } from './session.mts'

function check(value: Wait) {
  if (value.kind === 'timeout') return value.ms
  // @ts-expect-error An idle result has no duration.
  return value.ms
}
if (check(await wait(async () => 1)) !== 20) throw new Error('Timeout lost')
if (check(await wait(async () => 0)) !== undefined) throw new Error('Unexpected duration')

const rejected = await wait(async () => 99).then(() => false, () => true)
if (!rejected) throw new Error('Invalid response accepted')
