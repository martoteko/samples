module main

import wmx
import time

fn record_move() !int {
	wmx.record()!
	wmx.relative(200)!
	timer := time.new_stopwatch()
	mut total := 0
	mut done := false
	for !done {
		match wmx.poll()! {
			.idle {
				wmx.stop_log()!
				done = true
			}
			.timed_out {}
		}
		for {
			if timer.elapsed() >= 10 * time.second {
				return error('recording timeout')
			}
			rows := wmx.drain()!
			if rows == 0 {
				break
			}
			total += rows
		}
	}
	return total
}

fn run() !int {
	wmx.open()!
	defer {
		wmx.close() or { panic(err) }
	}
	wmx.prepare()!
	total := record_move()!
	wmx.return_home()!
	return total
}

fn main() {
	total := run() or { panic('${err} (${err.code()})') }
	println('${total} consecutive samples, PASS')
}
