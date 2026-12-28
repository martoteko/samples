export type Request = (command: 'prepare' | 'record' | `relative ${number}` |
  'poll' | 'stop_log' | 'drain' | 'return_home') => Promise<number>
export function withSimulation<T>(run: (request: Request) => Promise<T>): Promise<T>
export function batches(request: Request): AsyncGenerator<number>
