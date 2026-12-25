---
name: add-message
description: Add or evolve NUbots protobuf messages and Neutron bindings. Use for shared C++ types, task payloads, wire compatibility, NBS recordings and NUsight generation.
---

# Add or change a message

Search [shared/message](../../../shared/message) for an existing contract. A private event inside one reactor
can use a local C++ type. Use a shared schema when consumers need the serialised type. Decide separately
whether the [Director](../nuclear-director/SKILL.md) should arbitrate a request.

## Follow one type through the build

[Look.proto](../../../shared/message/skill/Look.proto) illustrates the mapping.

- Source `shared/message/skill/Look.proto` declares package `message.skill` and message `Look`.
- Another schema imports `"message/skill/Look.proto"`. Built-ins such as `"Vector.proto"` come from
  [NUClear's proto directory](../../../nuclear/message/proto).
- The C++ consumer includes `"message/skill/Look.hpp"` and uses `message::skill::Look`.
  [Neutron](../../../nuclear/message/Neutron.cmake) generates the wrapper and underlying protobuf code.
- NBS identifies the type by its full name `message.skill.Look`. A package or type rename changes
  [lookup for existing recordings](../../../tools/utility/nbs/protobuf_types.py).

## Check compatibility

1. Check publishers, subscribers, task providers and config keys. Search for the C++ and dotted names.
   Document field meaning, frame, units, timestamp origin and what a missing or default value means.
2. Give new fields unused numbers. Preserve existing tags and wire types. Reserve removed field numbers
   and names. Check old constructor calls, especially when fields have identical C++ types.
3. Reconfigure after changing the file list. Run `./b build -j2 -- nuclear_message` and rebuild the
   consuming targets. `./b build -m` deletes generated message output and is only needed for a full rebuild.
4. Check [Buf inputs](../../../buf.yaml) and [NUsight generation](../../../nusight2/buf.gen.yaml).
   Use `./b yarn protobuf` for the TypeScript bindings. Edit the schema as the source of truth.
5. Test the changed consumer with default and populated fields. For recorded types, decode an older
   [NBS sample](../nbs/SKILL.md) and check values as well as successful parsing.
