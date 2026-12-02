"""Three-command controller matching HACKberry's logical servo groups."""


def actuator_id(model, name):
    return model.actuator(name).id


class HackberryController:
    """Map normalized firmware-style commands to articulated joint targets."""

    def __init__(self, model):
        self.index = [actuator_id(model, "index_servo"),
                      actuator_id(model, "index_linkage_follower")]
        self.others = []
        for finger in range(1, 4):
            self.others.extend((
                actuator_id(model, f"other_{finger}_servo"),
                actuator_id(model, f"other_{finger}_linkage_follower"),
            ))
        self.thumb = actuator_id(model, "thumb_servo")
        self.requested_position = 0.0
        self.position = 0.0
        self.is_thumb_open = True
        self.is_other_lock = False
        self._locked_other_commands = [0.0] * len(self.others)

    def set_position(self, value):
        self.requested_position = min(100.0, max(0.0, float(value)))

    def nudge(self, amount):
        self.set_position(self.requested_position + amount)

    def toggle_thumb(self):
        self.is_thumb_open = not self.is_thumb_open

    def toggle_other_lock(self, data):
        self.is_other_lock = not self.is_other_lock
        if self.is_other_lock:
            self._locked_other_commands = [float(data.ctrl[index]) for index in self.others]

    def reset(self):
        self.requested_position = 0.0
        self.position = 0.0
        self.is_thumb_open = True
        self.is_other_lock = False
        self._locked_other_commands = [0.0] * len(self.others)

    def advance(self, elapsed):
        # Firmware maximum: six position units per nominal 25 ms iteration.
        change = min(240.0 * elapsed, abs(self.requested_position - self.position))
        if self.position < self.requested_position:
            self.position += change
        else:
            self.position -= change

    def apply(self, data):
        if data is None:
            return
        fraction = self.position / 100.0
        index_commands = (1.35 * fraction, 1.55 * fraction)
        for actuator, command in zip(self.index, index_commands):
            data.ctrl[actuator] = command
        other_commands = [command for _ in range(3) for command in index_commands]
        if self.is_other_lock:
            other_commands = self._locked_other_commands
        for actuator, command in zip(self.others, other_commands):
            data.ctrl[actuator] = command
        data.ctrl[self.thumb] = 0.0 if self.is_thumb_open else -0.70
