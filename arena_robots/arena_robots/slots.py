"""The written names of a robot's mounts: slots by place (`top`), the slots of a placed part in its brackets (`top=arm/ur5e[tool=...]`), and the older spellings."""

from __future__ import annotations

import typing
from collections.abc import Collection, Iterable, Mapping

import attrs

from arena_robots.inline import split_top_level

if typing.TYPE_CHECKING:
    from arena_robots.assembly import AssemblySpec, Mount, Placement, ResolvedAssembly
    from arena_robots.catalog import Catalog

CLEAR = 'none'


class SlotError(ValueError):
    """A request that names no slot, or one slot twice."""


@attrs.define
class Translation:
    """Directives keyed by mount id or part type, with one line per older spelling they used."""

    parts: dict[str, list[str]] = attrs.field(factory=dict)
    notices: list[str] = attrs.field(factory=list)


def take_slots(value: str, slots: Collection[str]) -> tuple[str, list[tuple[str, str]]]:
    """A part value without the bracket entries that fill its slots, and those entries."""
    head, bracket, rest = value.partition('[')
    if not bracket or not rest.endswith(']') or not slots:
        return value, []
    kept: list[str] = []
    taken: list[tuple[str, str]] = []
    for item in split_top_level(rest[:-1]):
        key, sep, raw = item.partition('=')
        if sep and key.strip() in slots:
            taken.append((key.strip(), raw.strip()))
        else:
            kept.append(item)
    return (f'{head}[{",".join(kept)}]' if kept else head), taken


def carried(spec: AssemblySpec, mount: Mount) -> dict[str, Mount]:
    """The slots of the part on ``mount``, by the name its brackets use."""
    return {other.path[-1]: other for other in spec.mounts.values() if other.slot and other.slot[:-1] == mount.path}


def _by_path(spec: AssemblySpec) -> dict[tuple[str, ...], Mount]:
    return {mount.path: mount for mount in spec.mounts.values()}


def written(placements: Iterable[Placement], mount: Mount, inner: str = '') -> str:
    """The directive that places the part on ``mount``, ``inner`` standing in its brackets."""
    by_id = {placement.mount.name: placement for placement in placements}
    placement = by_id[mount.name]
    value = f'{placement.type}/{placement.variant}' + (f'[{inner}]' if inner else '')
    chained = mount.chained_parent
    if len(mount.path) == 1 or chained is None or chained[0] not in by_id:
        return f'{mount.path[-1]}={value}'
    return written(by_id.values(), by_id[chained[0]].mount, f'{mount.path[-1]}={value}')


class _Translator:
    def __init__(self, spec: AssemblySpec, directives: Mapping[str, list[str]], catalog: Catalog) -> None:
        self.spec = spec
        self.directives = directives
        self.catalog = catalog
        self.paths = _by_path(spec)
        self.types = {t for mount in spec.mounts.values() for t in mount.accepts}
        self.spelled: dict[str, str] = {}
        self.out = Translation()

    def run(self) -> Translation:
        for lhs, values in self.directives.items():
            mount = self._mount(lhs)
            if mount is not None:
                self._fill(mount, values, lhs)
            else:
                self._shorthand(lhs, values)
        return self.out

    def _mount(self, lhs: str) -> Mount | None:
        mount = self.paths.get(tuple(lhs.split('.')))
        if mount is not None:
            return mount
        mount = self.spec.mounts.get(lhs)
        if mount is None:
            return None
        if not mount.renamed:
            raise SlotError(f"'{lhs}' is written {self._example(mount)}")
        self.out.notices.append(f"{lhs}= is an older name, write {self._example(mount)}")
        return mount

    def _example(self, mount: Mount) -> str:
        text = f'{mount.path[-1]}=...'
        while len(mount.path) > 1:
            mount = self.paths[mount.path[:-1]]
            text = f'{mount.path[-1]}={next(t for t in mount.accepts if t in ("arm", "lift"))}/...[{text}]'
        return text

    def _put(self, mount: Mount, values: list[str], spelling: str) -> None:
        first = self.spelled.setdefault(mount.name, spelling)
        if first != spelling:
            raise SlotError(f"'{first}' and '{spelling}' name the same slot '{mount.label}', write one of them")
        self.out.parts.setdefault(mount.name, []).extend(values)

    def _fill(self, mount: Mount, values: list[str], spelling: str) -> None:
        slots = carried(self.spec, mount)
        own: list[str] = []
        inner: list[tuple[str, str]] = []
        for value in values:
            rest, taken = take_slots(value, slots)
            inner += taken
            if not self._moved(mount, rest):
                own.append(rest)
        if own:
            self._put(mount, own, spelling)
        for slot, value in inner:
            self._fill(slots[slot], [value], f'{spelling}[{slot}=]')
        if own == [CLEAR] and spelling not in self.spec.mounts:
            defaults = {part.mount for parts in self.spec.defaults.values() for part in parts}
            for slot, child in slots.items():
                if child.name in defaults and child.name not in self.directives:
                    self._fill(child, [CLEAR], f'{spelling}[{slot}=]')

    def _moved(self, mount: Mount, value: str) -> bool:
        """Send a part this slot held in older requests to the mount that holds its type now."""
        if not mount.moved:
            return False
        head, bracket, rest = value.partition('[')
        if head == CLEAR:
            for type_, target in mount.moved.items():
                if target not in self.directives and type_ not in self.directives:
                    self._put(self.spec.mounts[target], [CLEAR], f'{mount.label}=')
                    self.out.notices.append(f"{mount.label}=none leaves out the {type_} on '{target}', write {target}=none")
            return True
        type_, slash, variant = head.partition('/')
        if not slash:
            variant = head
            type_ = next((t for t in (*mount.accepts, *mount.moved) if self.catalog.owner(t, variant) is not None), '')
        if type_ not in mount.moved:
            return False
        target = self.spec.mounts[mount.moved[type_]]
        self._put(target, [f'{type_}/{variant}{bracket}{rest}'], f'{mount.label}=')
        self.out.notices.append(f"{mount.label}={head} puts the {type_} on '{target.label}', write {target.label}={type_}/{variant}")
        return True

    def _shorthand(self, lhs: str, values: list[str]) -> None:
        hosts = [mount for mount in self.spec.mounts.values() if lhs in mount.accepts]
        slots = {slot: child for mount in hosts for slot, child in carried(self.spec, mount).items()}
        own: list[str] = []
        inner: list[tuple[str, str]] = []
        for value in values:
            rest, taken = take_slots(value, slots)
            if taken and (len(hosts) != 1 or len(values) != 1):
                raise SlotError(f"'{lhs}={value}': name the slot of the {lhs}, one of {sorted(mount.label for mount in hosts)}")
            own.append(rest)
            inner += taken
        self.out.parts.setdefault(lhs, []).extend(own)
        for slot, value in inner:
            self._fill(slots[slot], [value], f'{lhs}[{slot}=]')


def translate(spec: AssemblySpec, directives: Mapping[str, list[str]], catalog: Catalog) -> Translation:
    """Directives in any spelling as directives keyed by mount id or part type."""
    return _Translator(spec, directives, catalog).run()


def frame_ids(spec: AssemblySpec, frames: Mapping[str, str], resolved: ResolvedAssembly) -> dict[str, str]:
    """Frame overrides keyed by mount id, keys that name no mount kept as they are."""
    paths = _by_path(spec)
    placed = {placement.mount.name for placement in resolved.placements}
    out: dict[str, str] = {}
    for key, frame in frames.items():
        mount = paths.get(tuple(key.split('.'))) or spec.mounts.get(key)
        name = key if mount is None else mount.name
        if mount is not None and mount.moved and name not in placed:
            name = next(iter(mount.moved.values()))
        if out.setdefault(name, frame) != frame:
            raise SlotError(f"frames: '{key}' names a slot another key already names")
    return out


def cap_ids(spec: AssemblySpec, caps: Mapping[str, object]) -> dict[str, object]:
    """Cap overrides whose instance is written by slot (`gripper.top.tool.<path>`), keyed by mount id."""
    out: dict[str, object] = {}
    for key, value in caps.items():
        cap, _, rest = key.partition('.')
        steps = tuple(rest.split('.'))
        named = [mount for mount in spec.mounts.values() if cap in mount.accepts and steps[: len(mount.path)] == mount.path]
        mount = max(named, key=lambda m: len(m.path), default=None)
        name = key if mount is None else '.'.join((cap, mount.name, *steps[len(mount.path) :]))
        if name in out:
            raise SlotError(f"cap overrides name '{name}' twice, once by slot and once by id")
        out[name] = value
    return out
