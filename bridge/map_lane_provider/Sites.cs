using TruckLib.ScsMap;

// Where the lane ends at a site or a ferry (P1-14, fourth drive 2026-12-01, README "하적장과 페리 터미널"). A site is
// a prefab with a company, service (gas station, service station, truck dealer, parking, recruitment agency, weigh
// station) or garage item; the lane does not drive into one it has no truck curves through, nor into one where the
// route ends: it ends at its entry node. A ferry entrance prefab ends the lane as before.
// The game also draws ways no road is drawn for: road looks with invisible: true ("invis road 1" blke40, blke_40 and
// five more on 1.62.3.3; 2,654 roads, 114 km, none with AI traffic) and the /invis/ prefabs joining them. They are GPS
// lines across terminals, yards, plazas and border crossings. Where such a way leads only into a ferry or a site, the
// lane ends where the way begins: at Porto-Vecchio the game's route to the ferry ran on three of them through the
// terminal, and the lane on their -2.25 m line hit the fence beside the terminal's gate (21:25:50.9).
record SiteInfo(string Kind, ulong Prefab, string? Name, string? City, ulong Node)
{
    // Kind: company, gas_station, service_station, truck_dealer, parking, recruitment, weigh_station, garage (a site
    // prefab), ferry or train (a ferry entrance prefab; Name its port), yard (a way without drawn roads that ends
    // nowhere). Prefab 0 for a yard and for a ferry known only from the route's gap.
    public object Json() => new {kind = Kind, prefab = Prefab == 0 ? null : Prefab.ToString("x"), name = Name, city = City, node = Node.ToString("x")};
    public string Describe() => $"{Kind}{(Name is null ? "" : " " + Name)}{(City is null ? "" : " " + City)}{(Prefab == 0 ? "" : $" prefab {Prefab:x}")} at node {Node:x}";
}

static class Sites
{
    const int MaxItems = 64;   // items of a way without drawn roads looked through (the longest on the map: 13 roads)
    public static string ServiceKind(ServiceType type) => type switch
    {
        ServiceType.GasStation => "gas_station", ServiceType.ServiceStation => "service_station", ServiceType.TruckDealer => "truck_dealer",
        ServiceType.Parking => "parking", ServiceType.Recruitment => "recruitment", ServiceType.WeighStation or ServiceType.WeighStationCat => "weigh_station",
        _ => "service",
    };
    // The ferry entrance or site prefab entered at node (null for other prefabs).
    public static SiteInfo? Of(World world, Prefab prefab, ulong node)
    {
        if (prefab.Ferry is not null || prefab.IsFerryEntrance)
        {
            var ferry = prefab.Ferry as Ferry;
            return new(ferry?.TrainTransport == true ? "train" : "ferry", prefab.Uid, ferry?.Port.ToString(), null, node);
        }
        return world.Site(prefab) is {} s ? new(s.Kind, prefab.Uid, s.Name, s.City, node) : null;
    }
    static IMapObject? Other(INode node, ulong from) =>
        node.ForwardItem?.Uid == from ? node.BackwardItem : node.BackwardItem?.Uid == from ? node.ForwardItem : null;
    // The ferry or site prefab on the other side of a node from item `from`.
    static SiteInfo? Beyond(World world, ulong node, ulong from) =>
        world.Map.Nodes.TryGetValue(node, out var n) && Other(n, from) is Prefab p ? Of(world, p, node) : null;
    // Where a way without drawn roads, entered from node into first (an invisible road or prefab), leads; null when
    // it comes back to the drawn road network (the lane goes on through it). RouteEnds: the route's goal lies at or in
    // what it leads into (route_end there, else site_entry).
    // - With a route that enters first at node: along the route's items to the first drawn road or prefab. A gap or
    //   a ferry entrance prefab: the ferry; a site prefab: the site; the route's end inside the way: the ferry or site
    //   at its last node, else a yard there; a drawn road or another prefab: null (a border plaza, a toll plaza).
    // - Otherwise every way through it (up to MaxItems items): null when one reaches a drawn road or a prefab that is
    //   not a site, else the ferry, the site or a yard (a way that ends nowhere), in that order.
    public static (SiteInfo Site, bool RouteEnds)? Into(World world, INode node, IMapObject first)
    {
        if (world.Route is RouteGuide route && route.From(first.Uid, node.Uid).Take(MaxItems + 1).ToList() is {Count: > 0} items)
        {
            ulong lastUid = 0, lastExit = node.Uid;
            foreach (var (kind, uid, entry, exit) in items.Take(MaxItems))
            {
                if (kind == "gap") return (Beyond(world, entry, lastUid) ?? new("ferry", 0, null, null, entry), false);
                // An item of a sector not loaded yet counts as drawn: the lane goes on and meets it.
                if (!world.Map.MapItems.TryGetValue(uid, out var item)) return null;
                if (!world.Invisible(item)) return item is Prefab p && Of(world, p, entry) is {} site ? (site, route.EndsIn(uid) || route.Last?.Exit == entry) : null;
                lastUid = uid;lastExit = exit;
            }
            if (items.Count > MaxItems) return null;
            var end = Beyond(world, lastExit, lastUid) ?? new("yard", 0, null, null, lastExit);
            return (end, end.Kind is not ("ferry" or "train"));
        }
        var seen = new HashSet<ulong> {first.Uid};
        var queue = new Queue<(IMapObject Item, ulong Entry)>([(first, node.Uid)]);
        SiteInfo? found = null;
        static int Rank(SiteInfo s) => s.Kind is "ferry" or "train" ? 2 : s.Kind == "yard" ? 0 : 1;
        while (queue.Count > 0)
        {
            var (item, entry) = queue.Dequeue();
            IEnumerable<INode> ways = item switch
            {
                Road r => [r.Node.Uid == entry ? r.ForwardNode : r.Node],
                Prefab p => p.Nodes.Where(x => x.Uid != entry),
                _ => [],
            };
            foreach (var n in ways)
            {
                var next = Other(n, item.Uid);
                SiteInfo? here;
                if (next is null) here = new("yard", 0, null, null, n.Uid);
                else if (next is not MapItem) return null;   // a sector not loaded: unknown, the lane goes on
                else if (world.Invisible(next)) {if (seen.Add(next.Uid)) {if (seen.Count > MaxItems) return null;queue.Enqueue((next, n.Uid));}continue;}
                else if (next is Prefab p && Of(world, p, n.Uid) is {} site) here = site;
                else return null;   // a drawn road or prefab: the way comes back to the network
                if (found is null || Rank(here) > Rank(found)) found = here;
            }
        }
        return found is null ? null : (found, false);
    }
}
