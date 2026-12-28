module main

import wmx

fn main() {
	assert wmx.decode(0)! == .idle
	assert wmx.decode(1)! == .timed_out
	_ := wmx.decode(-65552) or {
		assert err.code() == -65552
		return
	}
	panic('unexpected success')
}
