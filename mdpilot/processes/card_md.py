import time

from openpilot.mdpilot.features.follow_cruise.card import FollowCard
from openpilot.mdpilot.runtime.guard import guarded

# selfdrived sends onroadEvents at least every second. When it stops, controlsd keeps its last state and panda keeps
# allowing control, so steering ends here, once the driver has had as long as in a soft disable to react to the warning
# from the screen and the speaker.
SELFDRIVED_TIMEOUT = 9.


def build(Car):
  class CarMd(Car):
    def __init__(self, *args, **kwargs):
      super().__init__(*args, **kwargs)
      self.md_follow = guarded(FollowCard.create, "follow_cruise", "card", self.CP, self.CI)

    def state_update(self):
      CS, RD = super().state_update()
      self.md_follow.call("update_car_state", CS)
      return CS, RD

    def controls_update(self, CS, CC):
      if self.sm.all_alive(['carControl']):
        self.md_follow.call("push_command", self.CI)
      if CC.latActive and time.monotonic() - self.sm.recv_time['onroadEvents'] > SELFDRIVED_TIMEOUT:
        CC = CC.as_builder()
        CC.latActive = False
        CC = CC.as_reader()
      super().controls_update(CS, CC)

  return CarMd
