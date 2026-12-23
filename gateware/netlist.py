# Exports the connections between the modules of a finalized Migen/LiteX design as JSON.
#
# The netlist is extracted from the Migen statements, before synthesis:
# - Links are followed through local signals and combinatorial logic, up to a module port, a register
#   or a HDL instance.
# - They are tracked per signal, not per bit: When a signal packs several others, all of them are
#   considered connected to its readers.
# - The content of HDL instances (VHDL/Verilog) is not visible, only their ports are.
# - The ready signals of streams are omitted, links only follow the direction of the data.

import re

from migen import ClockSignal, Record, Signal
from migen.fhdl.specials import Instance, SPECIAL_INPUT, _MemoryPort
from migen.fhdl.structure import Case, If, _Assign
from migen.fhdl.tools import list_signals, list_targets
from migen.genlib.cdc import MultiReg

from litex.soc.interconnect import stream

from gateware.helpers import _get_definition, _get_submodules, _is_csr, write_json

# Vendor primitives (BUFG, FDCE...) are seen as logic of their module, not as blocks.
_PRIMITIVE = re.compile(r"[A-Z0-9_]+")

_KINDS = ["signal", "irq", "bus", "stream"] # By increasing priority.

# Helpers ------------------------------------------------------------------------------------------

def _iter_assigns(statements, conditions=()):
    """Yield the (assign, conditions) of nested statements."""
    if isinstance(statements, _Assign):
        yield statements, conditions
    elif isinstance(statements, (list, tuple)):
        for statement in statements:
            yield from _iter_assigns(statement, conditions)
    elif isinstance(statements, If):
        for branch in (statements.t, statements.f):
            yield from _iter_assigns(branch, (*conditions, statements.cond))
    elif isinstance(statements, Case):
        for branch in statements.cases.values():
            yield from _iter_assigns(branch, (*conditions, statements.test))

def _iter_signals(value, depth=0):
    """Yield (signal, kind) for the signals of a port: Signal, Record/Endpoint or AXI interface."""
    if isinstance(value, Signal):
        yield value, "signal"
    elif isinstance(value, Record):
        kind = "stream" if isinstance(value, stream.Endpoint) else "bus"
        for signal in value.flatten():
            yield signal, kind
    elif isinstance(value, (list, tuple)):
        for item in value:
            yield from _iter_signals(item, depth)
    elif depth == 0 and hasattr(value, "aw") and hasattr(value, "ar"):
        for channel in vars(value).values():
            for signal, _ in _iter_signals(channel, depth + 1):
                yield signal, "bus"

def _iter_ready(value):
    if isinstance(value, stream.Endpoint):
        yield value.ready
    elif isinstance(value, (list, tuple)):
        for item in value:
            yield from _iter_ready(item)
    elif hasattr(value, "aw") and hasattr(value, "ar"):
        for channel in vars(value).values():
            if isinstance(channel, stream.Endpoint):
                yield channel.ready

def _iter_csr_signals(csr):
    todo, seen = [csr], set()
    while todo:
        obj = todo.pop()
        if id(obj) in seen:
            continue
        seen.add(id(obj))
        if isinstance(obj, Signal):
            yield obj
        elif isinstance(obj, Record):
            todo += obj.flatten()
        elif isinstance(obj, (list, tuple)):
            todo += obj
        elif _is_csr(obj) or type(obj).__name__ == "CSRAccess":
            todo += vars(obj).values()

# Extraction ---------------------------------------------------------------------------------------

class _Netlist:
    def __init__(self, soc):
        self.soc     = soc
        self.paths   = {}  # Module id -> path, without the name of the SoC.
        self.modules = {}  # Path      -> exported module.
        self.logic   = []  # (path, comb, sync, specials) of each module.
        self.ports   = {}  # Signal id -> (path, port, kind) of the module declaring it.
        self.users   = {}  # Signal id -> paths of the modules using it.
        self.regs    = {}  # Signal id -> path of the module registering it.
        self.sources = {}  # Signal id -> drivers of a combinatorial signal: signals or end points.
        self.ignored = set()
        self.links   = {}

        self.collect_modules(soc, "")
        self.collect_ignored()
        self.collect_ports()
        self.collect_domains()
        self.collect_drivers()
        self.collect_links()

    def add_module(self, path, type, kind, sites=((None, None), (None, None)), csrs=0):
        self.modules[path] = {
            "path"      : path,
            "type"      : type,
            "kind"      : kind,
            "domains"   : set(),
            "csrs"      : csrs,
            "def_file"  : sites[0][0],
            "def_line"  : sites[0][1],
            "inst_file" : sites[1][0],
            "inst_line" : sites[1][1],
        }

    def collect_modules(self, mod, path, inst_site=(None, None)):
        self.paths[id(mod)] = path
        sites = (_get_definition(mod.__class__), inst_site)
        csrs  = sum(_is_csr(value) for value in vars(mod).values())
        self.add_module(path, mod.__class__.__name__, "module", sites, csrs)
        self.logic.append((path, mod, *vars(mod).get("_own_logic", ((), (), ()))))
        for name, child in _get_submodules(mod):
            if id(child) not in self.paths:
                site = vars(child).get("_inst_sites", {}).get(id(mod), (None, None))
                self.collect_modules(child, f"{path}.{name}" if path else name, site)

    def collect_ignored(self):
        # Clocks/resets are described by the domains, CSRs by their number.
        for cd in self.soc._fragment.clock_domains:
            self.ignored.update(id(signal) for signal in (cd.clk, cd.rst) if signal is not None)
        for _, mod, *_ in self.logic:
            for value in vars(mod).values():
                if _is_csr(value):
                    self.ignored.update(id(signal) for signal in _iter_csr_signals(value))

    def collect_ports(self):
        platform = getattr(self.soc, "platform", None)
        self.pads = set()
        for resource, pads in getattr(getattr(platform, "constraint_manager", None), "matched", []):
            path = f"pads:{resource[0]}" + (f"[{resource[1]}]" if resource[1] else "")
            for signal, _ in _iter_signals(pads):
                self.ports[id(signal)] = (path, "", "signal")
                self.pads.add(path)
        # A module often references the ports of its submodules, the deepest one is the owner.
        for path, mod, *_ in sorted(self.logic, key=lambda logic: -logic[0].count(".") - bool(logic[0])):
            for name, value in vars(mod).items():
                if _is_csr(value) or name in ["_own_logic", "_inst_sites"]:
                    continue
                for signal, kind in _iter_signals(value):
                    if name in ["irq", "interrupt"]:
                        kind = "irq"
                    self.ports.setdefault(id(signal), (path, name, kind))
                self.ignored.update(id(signal) for signal in _iter_ready(value))

    def collect_domains(self):
        # Clock domains get renamed while finalizing, only the final design has the actual ones.
        fragment = self.soc._fragment
        # Some modules (ex LiteX's ClockDomainCrossing) use local domains clocked by an other one.
        clocks  = {id(cd.clk): cd.name for cd in fragment.clock_domains}
        aliases = {}
        def get_clock(value):
            # Generating the Verilog replaces the ClockSignals by the signals of the domains.
            return value.cd if isinstance(value, ClockSignal) else clocks.get(id(value))
        for assign, conditions in _iter_assigns(fragment.comb):
            clock, source = get_clock(assign.l), get_clock(assign.r)
            if clock and source and clock != source and not conditions:
                aliases[clock] = source
        def get_domain(cd):
            seen = set()
            # sys is always known by its name, even when clocked by an other domain.
            while cd in aliases and cd not in seen and cd != "sys":
                seen.add(cd)
                cd = aliases[cd]
            return cd
        self.get_domains    = lambda values: {get_domain(cd) for cd in map(get_clock, values) if cd}
        self.get_domain     = get_domain
        self.signal_domains = {}
        for cd, statements in fragment.sync.items():
            for signal in list_targets(statements):
                self.signal_domains[id(signal)] = get_domain(cd)

    # Users of the signals, and what drives them.

    def use(self, path, signals):
        for signal in signals:
            self.users.setdefault(id(signal), set()).add(path)

    def collect_drivers(self):
        self.assigns   = []  # (path, registered, targets, sources)
        self.instances = []  # (path of the instance, port, kind, is input, signals)
        for path, _, comb, sync, specials in self.logic:
            for registered, statements in ((False, comb), (True, sync)):
                for assign, conditions in _iter_assigns(statements):
                    self.add_assign(path, registered, list_targets(assign),
                        list_signals(assign.r) | list_signals(assign.l) - list_targets(assign.l) |
                        set().union(*(list_signals(condition) for condition in conditions)))
            for special in sorted(specials, key=lambda special: special.duid):
                self.add_special(path, special)

    def add_assign(self, path, registered, targets, sources, domains=()):
        domains = set(domains)
        self.use(path, targets | sources)
        self.assigns.append((path, registered, targets, sources))
        for signal in targets:
            if registered:
                self.regs[id(signal)] = path
                domains.add(self.signal_domains.get(id(signal)))
            else:
                self.sources.setdefault(id(signal), set()).update(sources)
        self.modules[path]["domains"] |= {domain for domain in domains if domain}

    def add_special(self, path, special):
        if isinstance(special, Instance) and not _PRIMITIVE.fullmatch(special.of):
            name = base = f"{path}.{special.of}" if path else special.of
            index = 1
            while name in self.modules:
                name   = f"{base}_{index}"
                index += 1
            self.add_module(name, special.of, "instance")
            for item in special.items:
                # As for LiteX's streams, only follow the direction of the data.
                if not isinstance(item, Instance._IO) or item.name.lower().endswith("tready"):
                    continue
                kind = "stream" if "axis" in item.name.lower() else "signal"
                self.modules[name]["domains"] |= self.get_domains([item.expr])
                signals = list_signals(item.expr)
                self.use(path, signals)
                if not isinstance(item, Instance.Output):
                    self.instances.append((name, item.name, kind, True, signals))
                if not isinstance(item, Instance.Input):
                    self.instances.append((name, item.name, kind, False, signals))
                    for signal in signals:
                        self.sources.setdefault(id(signal), set()).add((name, item.name, kind))
            return
        inputs, outputs = set(), set()
        for obj, attr, direction in special.iter_expressions():
            signals = list_signals(getattr(obj, attr))
            if direction == SPECIAL_INPUT:
                inputs |= signals
            else:
                outputs |= signals
        registered = isinstance(special, (MultiReg, _MemoryPort))
        domains    = set()
        if isinstance(special, MultiReg):
            domains = {self.get_domain(special.odomain)}
        elif isinstance(special, _MemoryPort):
            domains = self.get_domains([special.clock])
        self.add_assign(path, registered, outputs, inputs, domains)

    # Links.

    def is_port(self, signal):
        """A signal of a module is one of its ports when used from outside the module."""
        port = self.ports.get(id(signal))
        if port is None:
            return False
        path = port[0]
        if path in self.pads:
            return True
        return path != "" and any(user != path and not user.startswith(path + ".")
            for user in self.users.get(id(signal), ()))

    def resolve(self, signals):
        """Return the end points driving signals, as {(path, port, kind)}."""
        points, seen, todo = set(), set(), list(signals)
        while todo:
            source = todo.pop()
            if isinstance(source, tuple):
                points.add(source)
                continue
            if id(source) in seen or id(source) in self.ignored:
                continue
            seen.add(id(source))
            if self.is_port(source):
                points.add(self.ports[id(source)])
            elif id(source) in self.regs:
                points.add((self.regs[id(source)], "", "signal"))
            else:
                todo += self.sources.get(id(source), ())
        return points

    def add_links(self, sources, target, signals):
        for source in sources:
            if source[:2] != target[:2]:
                widths = self.links.setdefault((source, target), {})
                widths.update({id(signal): len(signal) for signal in signals})

    def collect_links(self):
        for path in sorted(self.pads):
            self.add_module(path, "Pads", "pads")
        for path, registered, targets, sources in self.assigns:
            if registered:
                targets = {signal for signal in targets if id(signal) not in self.ignored}
                for source in sources:
                    self.add_links(self.resolve([source]), (path, "", "signal"), [source])
                drivers = {(path, "", "signal")}
            else:
                drivers = self.resolve(sources)
            for target in targets:
                if self.is_port(target) and id(target) not in self.ignored:
                    self.add_links(drivers, self.ports[id(target)], [target])
        for path, port, kind, is_input, signals in self.instances:
            for signal in signals:
                if is_input:
                    self.add_links(self.resolve([signal]), (path, port, kind), [signal])
                elif self.is_port(signal) and id(signal) not in self.ignored:
                    self.add_links({(path, port, kind)}, self.ports[id(signal)], [signal])

    def to_dict(self, name):
        links = {}
        for (source, target), widths in self.links.items():
            kind = max(source[2], target[2], key=_KINDS.index)
            key  = (*source[:2], *target[:2])
            width, other = links.get(key, (0, kind))
            links[key] = (width + sum(widths.values()), max(kind, other, key=_KINDS.index))
        return {
            "version" : 1,
            "name"    : name,
            "modules" : [{**module, "domains": sorted(module["domains"])} for module in self.modules.values()],
            # Source path, source port, target path, target port, width, kind.
            # The port is empty for the logic of the module itself.
            "links"   : [[*key, *value] for key, value in sorted(links.items())],
        }

def write_netlist_json(soc, outfile="soc_netlist.json", name="SoC"):
    """Write the netlist of a finalized SoC to a JSON file."""
    write_json(_Netlist(soc).to_dict(name), outfile)
