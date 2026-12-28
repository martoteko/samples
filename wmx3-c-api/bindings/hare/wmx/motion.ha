use types::c;

export type failure = !i32;
export type idle = void;
export type timedout = void;

export fn check(code: i32) (void | failure) = {
	if (code != 0) return code: failure;
};

export fn simulation(path: str) (*opaque | failure) = {
	if (abi_version() != 1) return -2: failure;
	const dir = match (c::fromstr(path)) {
	case let p: *c::char => yield p;
	case => return -6: failure;
	};
	defer free(dir);
	let device: nullable *opaque = null;
	check(open(dir: *u8, 0, 10000, &device))?;
	return match (device) {
	case let p: *opaque => yield p;
	case null => return -5: failure;
	};
};

export fn wait_for(d: *opaque, id: u32, ms: u32) (idle | timedout | failure) = {
	const rc = wait(d, id, ms);
	switch (rc) {
	case 0 => return idle;
	case 65616 => return timedout;
	case => return rc: failure;
	};
};

// Only the initialized prefix is borrowed, until the next read.
export fn read_batch(d: *opaque, buf: []LogSample) ([]LogSample | failure) = {
	if (len(buf) == 0 || len(buf) > 0xffffffff) return -1: failure;
	let n = 0u32, overflow = 0u32;
	check(log_read(d, &buf[0], len(buf): u32, &n, &overflow))?;
	if (overflow != 0 || n > len(buf)) return -4: failure;
	return buf[..n];
};
