from .output import AnetMarlinSdPlugin


def getMetaData():
    return {}


def register(app):
    return {"output_device": AnetMarlinSdPlugin(app)}
