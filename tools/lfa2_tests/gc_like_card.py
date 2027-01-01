"""pytest plugin: no garbage collection inside a test, as in card on the device (config_realtime_process turns it off).

On a PC a collection takes over 100 ms with everything loaded, and tests with a 30 ms limit then failed at random places.
"""
import gc

import pytest


def pytest_collection_finish(session):
  gc.collect()
  gc.freeze()  # imported modules stay out of every later collection


@pytest.hookimpl(tryfirst=True)
def pytest_runtest_setup(item):
  gc.disable()  # conftest.py turns it on again after each test
