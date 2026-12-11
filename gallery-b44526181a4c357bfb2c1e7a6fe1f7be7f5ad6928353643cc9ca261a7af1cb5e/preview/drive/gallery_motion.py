from tank_motion import Runtime
class GalleryRuntime:
    def __init__(self,config):
        self.runtime=Runtime(config)
        self.runtime.step([dict(type="mode",enabled=False)],0)
    def step(self,events,elapsed):
        return self.runtime.step([value for name,value in events if name=="event"],elapsed)
def create_runtime(config):return GalleryRuntime(config)
