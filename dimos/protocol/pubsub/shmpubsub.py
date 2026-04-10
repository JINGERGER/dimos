# Copyright 2025 Dimensional Inc.
#
# Licensed under the Apache License, Version 2.0 (the "License");
# you may not use this file except in compliance with the License.
# You may obtain a copy of the License at
#
#     http://www.apache.org/licenses/LICENSE-2.0
#
# Unless required by applicable law or agreed to in writing, software
# distributed under the License is distributed on an "AS IS" BASIS,
# WITHOUT WARRANTIES OR CONDITIONS OF ANY KIND, either express or implied.
# See the License for the specific language governing permissions and
# limitations under the License.

# Compatibility shim: the external dimos_lcm package imports from
# dimos.protocol.pubsub.shmpubsub, but the module now lives at
# dimos.protocol.pubsub.impl.shmpubsub.  Re-export everything.
from dimos.protocol.pubsub.impl.shmpubsub import *  # noqa: F401, F403
from dimos.protocol.pubsub.impl.shmpubsub import (  # noqa: F401
    BytesSharedMemory,
    PickleSharedMemory,
    SharedMemoryConfig,
    SharedMemoryPubSubBase,
)
