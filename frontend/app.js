const API = '/api';
const map = L.map('map').setView([11.0168, 76.98], 13);
L.tileLayer('https://tile.openstreetmap.org/{z}/{x}/{y}.png', {
  attribution: '&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap contributors</a>'
}).addTo(map);

const $ = id => document.getElementById(id);
const startSel = $('start'), destSel = $('destination');
let locations = [], safeStops = [], routeData = null, vehiclePos = null, vehicleIndex = 0;
let routeLayer = null, replannedLayer = null, previousLayer = null, emergencyLayer = null, stopLayer = null;
let vehicleMarker = null, startMarker = null, destinationMarker = null;
const eventLayer = L.layerGroup().addTo(map), safeLayer = L.layerGroup().addTo(map), failureLayer = L.layerGroup().addTo(map);
let activeEventEdge = null;

function hav(a, b) { const R = 6371000, p1 = a[0] * Math.PI / 180, p2 = b[0] * Math.PI / 180, dp = (b[0] - a[0]) * Math.PI / 180, dl = (b[1] - a[1]) * Math.PI / 180, x = Math.sin(dp / 2) ** 2 + Math.cos(p1) * Math.cos(p2) * Math.sin(dl / 2) ** 2; return 2 * R * Math.asin(Math.sqrt(x)); }
function point(id) { return locations.find(x => x?.id === id) }
function period() { const h = new Date().getHours(); if (h >= 7 && h < 10) return 'morning_peak'; if (h >= 10 && h < 14) return 'midday'; if (h >= 14 && h < 16) return 'afternoon'; if (h >= 16 && h < 20) return 'evening_peak'; return 'night' }
async function req(path, opt = {}) { const r = await fetch(API + path, { headers: { 'Content-Type': 'application/json' }, ...opt }); let d = {}; try { d = await r.json() } catch { } if (!r.ok) throw new Error(d.detail || 'Request failed'); return d }
function clearLayer(x) { if (x && map.hasLayer(x)) map.removeLayer(x) }
function message(text, kind = '') { const x = $('routeMessage'); if (x) { x.className = 'message ' + kind; x.textContent = text } }
function system(text, kind = 'ok') { const x = $('systemStatus'); if (x) { x.textContent = text; x.className = 'pill ' + kind } }
function algo(text) { const x = $('algoBadge'); if (x) x.textContent = text }
function fit() { const xs = [routeLayer, replannedLayer, emergencyLayer, stopLayer].filter(Boolean); if (xs.length) map.fitBounds(L.featureGroup(xs).getBounds(), { padding: [45, 45] }) }

async function init() {
  const health = await req('/health');
  locations = await req('/locations'); safeStops = await req('/safe_stops');
  for (const l of locations) { startSel.add(new Option(l.name, l.id)); destSel.add(new Option(l.name, l.id)) }
  if (point('gandhipuram')) startSel.value = 'gandhipuram';
  if (point('airport')) destSel.value = 'airport';
  if (!health.network?.nodes) system('NETWORK NOT READY', 'neutral');
}

async function createRoute() {
  resetRouteOnly();
  const a = point(startSel.value), b = point(destSel.value);
  if (!a || !b) { message('Start or destination location data is unavailable.', 'danger'); return }
  system('A* PLANNING', 'neutral'); message('Planning on the local Overture Transportation graph…');
  try {
    routeData = await req('/route', { method: 'POST', body: JSON.stringify({ start: { lat: a.lat, lon: a.lon }, destination: { lat: b.lat, lon: b.lon } }) });
    routeData.requested_start = { lat: a.lat, lon: a.lon }; routeData.requested_destination = { lat: b.lat, lon: b.lon };
    if (!routeData.road_geometry_available || routeData.geometry.length < 2) { system('ROAD GEOMETRY ERROR', 'neutral'); message('A* returned no usable local Overture road geometry. No straight-line fallback is displayed.', 'danger'); return }
    drawMainRoute(routeData); showSafeStops(); system('SYSTEM READY', 'ok'); algo('ROUTING: A* — INITIAL');
    message(`A* selected ${routeData.node_ids.length} Overture connector nodes on ${routeData.geometry_source}.`, 'success');
    const dstarStatus = $('dstarStatus'); if (dstarStatus) dstarStatus.innerHTML = 'D* Lite is initialized from the same local directed Overture graph.';
    const decisionTitle = $('decisionTitle'); if (decisionTitle) decisionTitle.textContent = 'Initial route decision';
    const decisionBody = $('decisionBody'); if (decisionBody) decisionBody.innerHTML = `<ul><li>A* selected the initial path using AERIS edge costs.</li><li>Road geometry is stored locally from Overture Transportation segments.</li><li>One-way direction is represented by directed graph edges.</li></ul>`;
    const vehicleResetBtn = $('vehicleResetBtn'); if (vehicleResetBtn) vehicleResetBtn.disabled = false;
    const mapHint = $('mapHint'); if (mapHint) mapHint.textContent = 'Drag 🚑 along the blue route, then trigger a failure or dynamic event.';
  } catch (e) { system('PLANNING ERROR', 'neutral'); message(e.message, 'danger') }
}
function resetRouteOnly() {
  clearLayer(routeLayer); clearLayer(replannedLayer); clearLayer(previousLayer); clearLayer(emergencyLayer); clearLayer(stopLayer); clearLayer(vehicleMarker); clearLayer(startMarker); clearLayer(destinationMarker);
  routeLayer = replannedLayer = previousLayer = emergencyLayer = stopLayer = vehicleMarker = startMarker = destinationMarker = null;
  eventLayer.clearLayers(); failureLayer.clearLayers(); safeLayer.clearLayers(); routeData = null; vehiclePos = null; vehicleIndex = 0; activeEventEdge = null;
  const dstarMetrics = $('dstarMetrics'); if (dstarMetrics) dstarMetrics.classList.add('hidden'); const failureModeInfo = $('failureModeInfo'); if (failureModeInfo) failureModeInfo.classList.add('hidden'); const emergencyInfo = $('emergencyInfo'); if (emergencyInfo) emergencyInfo.textContent = 'No emergency event active.';
  const routeHeadline = $('routeHeadline'); if (routeHeadline) routeHeadline.textContent = 'No route planned'; const routeDistance = $('routeDistance'); if (routeDistance) routeDistance.textContent = '—'; const routeCost = $('routeCost'); if (routeCost) routeCost.textContent = '—'; const routeNodes = $('routeNodes'); if (routeNodes) routeNodes.textContent = '—'; const roadMode = $('roadMode'); if (roadMode) roadMode.textContent = '—';
}
function drawMainRoute(r) {
  routeLayer = L.polyline(r.geometry, { color: '#45a5ff', weight: 6, opacity: .93 }).addTo(map);
  const sp = r.requested_start || r.start, dp = r.requested_destination || r.destination;
  startMarker = L.marker([sp.lat, sp.lon]).addTo(map).bindPopup(`<b>Start</b><br>${startSel.selectedOptions[0]?.text || ''}`);
  destinationMarker = L.marker([dp.lat, dp.lon]).addTo(map).bindPopup(`<b>Destination</b><br>${destSel.selectedOptions[0]?.text || ''}`);
  vehiclePos = r.geometry[0]; vehicleIndex = 0;
  vehicleMarker = L.marker(vehiclePos, { draggable: true, autoPan: true, icon: L.divIcon({ className: '', html: '<div class="vehicle-marker">🚑</div>', iconSize: [34, 34], iconAnchor: [17, 17] }) }).addTo(map).bindPopup('<b>Emergency Vehicle</b><br>Drag along the blue route.');
  vehicleMarker.on('drag', () => snapVehicleMarker()); vehicleMarker.on('dragend', () => { snapVehicleMarker(); message('Vehicle position updated. AERIS will evaluate from this exact route location.', 'success') });
  updateVehicleUI(); updateSummary(r); fit();
}
function snapVehicleMarker() { if (!vehicleMarker || !routeData?.geometry?.length) return; const ll = vehicleMarker.getLatLng(); let best = { point: routeData.geometry[0], index: 0, distance: Infinity }; const latScale = 111320, lonScale = 111320 * Math.cos(ll.lat * Math.PI / 180); for (let i = 0; i < routeData.geometry.length - 1; i++) { const a = routeData.geometry[i], b = routeData.geometry[i + 1], px = ll.lng * lonScale, py = ll.lat * latScale, ax = a[1] * lonScale, ay = a[0] * latScale, bx = b[1] * lonScale, by = b[0] * latScale, dx = bx - ax, dy = by - ay, den = dx * dx + dy * dy; let t = den ? ((px - ax) * dx + (py - ay) * dy) / den : 0; t = Math.max(0, Math.min(1, t)); const q = [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t], d = hav([ll.lat, ll.lng], q); if (d < best.distance) best = { point: q, index: i, distance: d } } vehiclePos = best.point; vehicleIndex = best.index; vehicleMarker.setLatLng(vehiclePos); updateVehicleUI() }
function updateVehicleUI() { if (!vehiclePos) return; $('vehiclePosition').textContent = `${vehiclePos[0].toFixed(5)}, ${vehiclePos[1].toFixed(5)}`; $('vehicleText').textContent = 'MANUAL'; $('vehicleDot').className = 'status-dot ok' }
function updateSummary(r) { $('routeHeadline').textContent = `${r.start.name} → ${r.destination.name}`; $('routeDistance').textContent = `${Number(r.distance_m).toLocaleString()} m`; $('routeCost').textContent = Number(r.cost).toFixed(0); $('routeNodes').textContent = r.node_ids.length; $('roadMode').textContent = 'OVERTURE' }
function resetVehicle() { if (!routeData?.geometry?.length) return; vehiclePos = routeData.geometry[0]; vehicleIndex = 0; vehicleMarker.setLatLng(vehiclePos); updateVehicleUI(); clearLayer(emergencyLayer); clearLayer(stopLayer); emergencyLayer = stopLayer = null; failureLayer.clearLayers(); $('vehicleText').textContent = 'MANUAL'; $('emergencyInfo').textContent = 'Vehicle position is under manual control.'; message('Vehicle returned to route start.', 'success') }
function showSafeStops() { safeLayer.clearLayers(); if (!routeData?.geometry?.length) return; const samples = routeData.geometry.filter((_, i) => i % Math.max(1, Math.floor(routeData.geometry.length / 100)) === 0); for (const s of safeStops) { const d = Math.min(...samples.map(p => hav(p, [s.lat, s.lon]))); if (d > 700) continue; L.marker([s.lat, s.lon], { icon: L.divIcon({ className: '', html: '<div class="safe-marker"></div>', iconSize: [14, 14], iconAnchor: [7, 7] }) }).addTo(safeLayer).bindTooltip(`${s.label}<br>Tier ${s.tier} · safety ${(s.base_safety * 100).toFixed(0)}%`) } }

async function triggerFailure(type) {
  if (!routeData || !vehiclePos) { message('Generate a route and position the vehicle first.', 'danger'); return }
  document.querySelectorAll('[data-failure]').forEach(b => b.classList.remove('active')); document.querySelector(`[data-failure="${type}"]`).classList.add('active');
  $('failureModeInfo').classList.remove('hidden'); $('failureModeInfo').textContent = `${type.replaceAll('_', ' ').toUpperCase()} at current vehicle position.`;
  $('vehicleDot').className = 'status-dot danger'; $('vehicleText').textContent = 'FAILURE'; failureLayer.clearLayers();
  const ic = L.divIcon({ className: '', html: '<div class="event-marker">!</div>', iconSize: [28, 28], iconAnchor: [14, 14] }); L.marker(vehiclePos, { icon: ic }).addTo(failureLayer).bindPopup(`<b>${type.replaceAll('_', ' ')}</b><br>Vehicle failure`).openPopup();
  try {
    const d = await req('/emergency', { method: 'POST', body: JSON.stringify({ failure: type, speed_kph: Number($('speed').value), current_lat: vehiclePos[0], current_lon: vehiclePos[1], time_period: period() }) });
    renderEmergency(d);
  } catch (e) { message(e.message, 'danger') }
}
function renderEmergency(d) {
  const s = d.safe_stop;
  const emergencyInfo = $('emergencyInfo'); const decisionTitle = $('decisionTitle'); const decisionBody = $('decisionBody');
  if (!s) { if (emergencyInfo) { emergencyInfo.className = 'message danger'; emergencyInfo.textContent = d.message || 'No safe stop is reachable from the current vehicle position.' } if (decisionTitle) decisionTitle.textContent = 'No safe stop'; if (decisionBody) decisionBody.innerHTML = '<ul><li>AERIS rejected candidates that failed reachability or capability constraints.</li><li>Move the vehicle to another position on the route and retry.</li></ul>'; return }
  if (emergencyInfo) { emergencyInfo.className = 'message success'; emergencyInfo.innerHTML = `SAFE STOP: <b>${s.label}</b> · ${s.distance_m} m · score ${s.score}`; }
  clearLayer(emergencyLayer); clearLayer(stopLayer);
  if (d.emergency_route?.geometry?.length > 1) { const g = d.emergency_route.geometry.slice(); if (hav(vehiclePos, g[0]) > 4) g.unshift(vehiclePos); emergencyLayer = L.polyline(g, { color: '#ff9b4a', weight: 7, opacity: .98 }).addTo(map) }
  stopLayer = L.circleMarker([s.lat, s.lon], { radius: 12, color: '#fff', weight: 3, fillColor: '#ff9b4a', fillOpacity: 1 }).addTo(map).bindPopup(`<b>RECOMMENDED SAFE STOP</b><br>${s.label}<br>Score: ${s.score}`).openPopup();
  if (decisionTitle) decisionTitle.textContent = `Safe stop selected: ${s.label}`; if (decisionBody) decisionBody.innerHTML = `<ul><li>Failure: ${d.failure}</li><li>Route distance: ${s.distance_m} m</li><li>Route deviation: ${s.route_deviation_m} m</li><li>AERIS selected the highest-ranked reachable candidate under the active vehicle constraints.</li></ul>`;
  algo('ROUTING: EMERGENCY A*'); message(`Orange route created from the manually selected vehicle position to ${s.label}.`, 'success'); fit();
}
function chooseAheadEdge() { if (!routeData?.edge_details?.length) return null; const n = routeData.coordinates || []; let best = Infinity, idx = 0; for (let i = 0; i < n.length; i++) { const d = hav(vehiclePos, [n[i].lat, n[i].lon]); if (d < best) { best = d; idx = i } } return routeData.edge_details[Math.min(Math.max(0, idx), routeData.edge_details.length - 1)] || null }
async function dynamicEvent(type) {
  if (!routeData || !vehiclePos) { message('Generate a route and position the vehicle first.', 'danger'); return }
  const edge = type === 'ROAD_REOPENED' ? activeEventEdge : chooseAheadEdge(); if (!edge) { message('No route edge is available for this event.', 'danger'); return } activeEventEdge = edge;
  try {
    const r = await req('/routing/update', { method: 'POST', body: JSON.stringify({ event_type: type, edge: { source: edge.source, target: edge.target }, current_lat: vehiclePos[0], current_lon: vehiclePos[1], time_period: period(), severity_multiplier: type === 'TRAFFIC_SPIKE' ? 3.5 : 2.5 }) });
    renderDynamic(type, r, edge);
  } catch (e) { message(e.message, 'danger') }
}
async function renderDynamic(type, r, edge) {
  eventLayer.clearLayers(); const iconChar = type === 'ROAD_BLOCKED' ? '!' : type === 'TRAFFIC_SPIKE' ? '🚦' : '⚠'; const ev = L.divIcon({ className: '', html: `<div class="event-marker">${iconChar}</div>`, iconSize: [28, 28], iconAnchor: [14, 14] }); if (vehiclePos) L.marker(vehiclePos, { icon: ev }).addTo(eventLayer).bindPopup(`<b>${type.replaceAll('_', ' ')}</b><br>${edge.road_name || 'Overture road segment'}`);
  const dstarMetrics = $('dstarMetrics'); const diagVertices = $('diagVertices'); const diagQueueOps = $('diagQueueOps'); const diagTime = $('diagTime'); const diagEdges = $('diagEdges'); const dstarStatus = $('dstarStatus'); const decisionTitle = $('decisionTitle'); const decisionBody = $('decisionBody');
  if (r.diagnostics && dstarMetrics) { dstarMetrics.classList.remove('hidden'); if (diagVertices) diagVertices.textContent = r.diagnostics.vertices_updated; if (diagQueueOps) diagQueueOps.textContent = r.diagnostics.queue_operations; if (diagTime) diagTime.textContent = r.diagnostics.replan_time_ms + ' ms'; if (diagEdges) diagEdges.textContent = r.changed_edges?.length || 0 }
  algo('ROUTING: D* LITE'); if (dstarStatus) dstarStatus.innerHTML = r.replanned ? `<b>D* Lite repaired the route.</b><br>${r.distance_m.toLocaleString()} m · new cost ${r.cost}` : `<b>D* Lite evaluated the event.</b><br>${r.reason}`;
  if (r.replanned && r.geometry?.length > 1) { if (!previousLayer && routeLayer) { previousLayer = routeLayer; previousLayer.setStyle({ color: '#8b98a7', weight: 4, dashArray: '7 8', opacity: .55 }) } routeData = r; clearLayer(replannedLayer); replannedLayer = L.polyline(r.geometry, { color: '#ff9b4a', weight: 6, opacity: .96 }).addTo(map); routeData.requested_start = { lat: vehiclePos[0], lon: vehiclePos[1] }; routeData.requested_destination = r.destination; const snap = snapToReturnedGeometry(vehiclePos, r.geometry); vehiclePos = snap.point; vehicleIndex = snap.index; if (vehicleMarker) vehicleMarker.setLatLng(vehiclePos); updateSummary(r); }
  if (decisionTitle) decisionTitle.textContent = `Dynamic event: ${type.replaceAll('_', ' ')}`; if (decisionBody) decisionBody.innerHTML = `<ul><li>Changed directed edge: ${edge.source} → ${edge.target}</li><li>${r.replanned ? 'The route changed; the previous A* path is retained as a dashed reference.' : 'The optimal route remained unchanged.'}</li><li>D* Lite reused its incremental search state.</li></ul>`;
  message(r.replanned ? 'D* Lite produced a new orange route.' : 'D* Lite confirmed the current route remains optimal.', 'success');
}
function snapToReturnedGeometry(pos, geometry) { let best = { point: geometry[0], index: 0, distance: Infinity }; for (let i = 0; i < geometry.length - 1; i++) { const a = geometry[i], b = geometry[i + 1]; const dA = hav(pos, a), dB = hav(pos, b); if (dA < best.distance) best = { point: a, index: i, distance: dA }; if (dB < best.distance) best = { point: b, index: i, distance: dB } } return best }
async function benchmark() { try { const benchmarkResults = $('benchmarkResults'); if (benchmarkResults) { benchmarkResults.classList.remove('hidden'); } const r = await req('/benchmark/compare'); const a = r.static.astar, ds = r.static.dstar, ad = r.dynamic.astar_from_scratch, dd = r.dynamic.dstar_incremental; if (benchmarkResults) { benchmarkResults.innerHTML = `<div class="bench-cell"><b>${a.time_ms} ms</b><span>A* initial</span></div><div class="bench-cell"><b>${ds.time_ms} ms</b><span>D* initial</span></div><div class="bench-cell"><b>${ad.time_ms} ms</b><span>A* replan</span></div><div class="bench-cell"><b>${dd.time_ms} ms</b><span>D* Lite replan</span></div><div class="bench-cell"><b>${ad.nodes_expanded}</b><span>A* nodes</span></div><div class="bench-cell"><b>${dd.vertices_updated}</b><span>D* vertices</span></div><div class="bench-cell"><b>${dd.queue_operations}</b><span>D* queue ops</span></div><div class="bench-cell"><b>${r.dynamic.costs_match ? 'PASS' : 'CHECK'}</b><span>cost parity</span></div>`; } message('Benchmark complete.', 'success') } catch (e) { message(e.message, 'danger') } }

$('routeBtn').onclick = createRoute; const vehicleResetBtn = $('vehicleResetBtn'); if (vehicleResetBtn) vehicleResetBtn.onclick = resetVehicle; const eventBlockBtn = $('eventBlockBtn'); if (eventBlockBtn) eventBlockBtn.onclick = () => dynamicEvent('ROAD_BLOCKED'); const eventTrafficBtn = $('eventTrafficBtn'); if (eventTrafficBtn) eventTrafficBtn.onclick = () => dynamicEvent('TRAFFIC_SPIKE'); const eventHazardBtn = $('eventHazardBtn'); if (eventHazardBtn) eventHazardBtn.onclick = () => dynamicEvent('HAZARD_DETECTED'); const eventReopenBtn = $('eventReopenBtn'); if (eventReopenBtn) eventReopenBtn.onclick = () => dynamicEvent('ROAD_REOPENED'); const benchmarkBtn = $('benchmarkBtn'); if (benchmarkBtn) benchmarkBtn.onclick = benchmark; const speed = $('speed'); if (speed) speed.oninput = () => { $('speedVal').textContent = speed.value }; document.querySelectorAll('[data-failure]').forEach(b => b.onclick = () => triggerFailure(b.dataset.failure)); init().catch(e => { system('STARTUP ERROR', 'neutral'); message(e.message, 'danger') });
