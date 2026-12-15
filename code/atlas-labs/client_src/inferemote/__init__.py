"""Source implementation of AIRemote's AIR-v4 inference protocol."""

__version__ = "3.0.0"


def __getattr__(name):
    # Importing the package on a client must never load the board's ACL runtime.
    if name == "AtlasRemote":
        from .atlas_remote import AtlasRemote
        return AtlasRemote
    if name == "RemoteFactory":
        from .remote_factory import RemoteFactory
        return RemoteFactory
    raise AttributeError(name)
