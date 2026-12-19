"""Offline route selection. The caller validates scan age and route clearance."""


class Navigator:
    """Refine Supervisor ACTIVE into stationary and directional states."""

    def __init__(self, supervisor):
        self.supervisor = supervisor
        self.state = 'STOPPED'
        self.direction = None
        self._failed = None
        self._last_scan = -1
        self._start_held = False

    def _observe(self, scan_id, routes):
        if type(scan_id) is not int or scan_id <= self._last_scan:
            return False
        # Consume even malformed observations; reset cannot make a scan new.
        self._last_scan = scan_id
        return type(routes) is tuple and all(
            type(route) is str and route in ('forward', 'left', 'right')
            for route in routes
        )

    def step(self, now, *, scan_id=None, routes=(), start=False, stopped=False,
             reset=False, cancel=False, fault=False, progress=False,
             complete=False, turn_done=False, pause=False):
        """Tick once, including while stationary or missing observations."""
        fresh = self._observe(scan_id, routes)
        start_edge = start is True and not self._start_held
        self._start_held = start is True
        stopped = stopped is True
        moving = self.state in ('EXPLORE', 'REORIENT')
        cleared = fresh and self.direction in routes
        turned = fresh and self.state == 'REORIENT' and turn_done is True
        translated = (self.state == 'EXPLORE' and cleared and
                      progress is True and not stopped and not reset)
        retry = (self.state == 'ASSESS' and fresh and stopped and
                 not routes and not reset)
        blocked = (reset or pause or self.state == 'RECOVER' or
                   (self.state == 'ASSESS' and not stopped) or
                   (moving and (not cleared or turned)))

        mission = self.supervisor.step(
            now, start=start_edge, stopped=stopped, reset=reset,
            cancel=cancel, fault=fault, fresh=fresh, blocked=blocked,
            progress=translated, retry=retry, complete=complete,
        )

        if translated or turned:
            self._failed = None
        elif moving and not cleared:
            self._failed = self.direction

        if mission != 'ACTIVE':
            self.direction = None
            self.state = mission
            if mission != 'HOLD':
                self._failed = None
        elif retry:
            self.state = 'RECOVER'
        elif self.state == 'ASSESS':
            self.direction = next(
                (route for route in routes if route != self._failed), routes[0]
            )
            self.state = 'EXPLORE' if self.direction == 'forward' else 'REORIENT'
        elif not moving:
            # Start and HOLD release never select motion on the same tick.
            self.state = 'ASSESS'
        return self.state
