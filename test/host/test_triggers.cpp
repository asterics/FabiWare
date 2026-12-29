/*
  Tests for the input / trigger modules, running on a PC (see test/run.sh).
  The user interaction is simulated in steps of 5 ms, like in the main loop of the firmware.
*/
#include "../../src/input/inputs.h"
#include "../../src/input/triggers.h"
#include "../../src/input/pressure_detector.h"
#include <cstdio>
#include <cstring>
#include <string>
#include <map>

enum { CLICK = 1, HOLD = 2, LOAD_PROFILE = 3 };   // substitutes for AT commands

static uint32_t now = 1000;
static std::string log_;
static std::map<std::string, bool> raw;
static int failures = 0, checks = 0;

void onInputEdge(uint8_t i, bool active, uint32_t t) { triggerEdge(i, active, t); }
bool triggerActionIsHold(uint8_t cmd) { return cmd == HOLD; }
static std::string sequence_;   // feedback for the user: number of completed steps, D = done, X = cancelled, L<n> = time of the n-th long press has passed
void triggerSequenceDone(uint8_t) { sequence_ += "D"; }
void triggerSequenceStep(uint8_t steps) { sequence_ += std::to_string(steps); }
void triggerSequenceCancelled() { sequence_ += "X"; }
void triggerLongPressReached(uint8_t number) { sequence_ += "L" + std::to_string(number); }
void triggerActionBegin(uint8_t t) {
  log_ += std::string(log_.empty() ? "" : " ") + "+" + triggerParam(t);
  if (triggers[t].action.cmd == LOAD_PROFILE) { clearTriggers(); addTrigger("press(b1)", CLICK, 0, "NEW"); addTrigger("press(b2)", CLICK, 0, "NEW2"); }
}
void triggerActionEnd(uint8_t t) { log_ += std::string(" -") + triggerParam(t); }

static void run(int ms) {
  for (int i = 0; i < ms; i += 5) {
    for (auto &r : raw) setInput(findInput(r.first.c_str()), r.second, now);
    updateTriggers(now);
    now += 5;
  }
}
static void down(const char *id, int ms = 50) { raw[id] = true; run(ms); }
static void up(const char *id, int ms = 50) { raw[id] = false; run(ms); }
static void tap(const char *id, int ms = 80, int pause = 100) { down(id, ms); up(id, pause); }

static void setup() {
  for (auto &r : raw) r.second = false;
  run(3000);
  clearTriggers(); clearInputs(); raw.clear(); log_ = sequence_ = "";
  for (const char *id : {"b1", "b2", "b3", "up", "down", "sip"}) registerInput(id, id, 0, 0);
  registerInput("strongsip", "", 0, 0, "sip");
  triggerTimings = {1000, 400, 750};
}
static void add(const char *steps, const char *name, uint8_t cmd = CLICK) {
  if (addTrigger(steps, cmd, 0, name) != TRIGGER_OK) { printf("FAIL cannot add %s\n", steps); failures++; }
}
static void expect(const char *what, const char *expected) {
  checks++;
  if (log_ != expected) { printf("FAIL %s\n     expected: %s\n     got:      %s\n", what, expected, log_.c_str()); failures++; }
  log_ = "";
}
static void expectSequence(const char *what, const char *expected) {
  checks++;
  if (sequence_ != expected) { printf("FAIL feedback: %s\n     expected: %s\n     got:      %s\n", what, expected, sequence_.c_str()); failures++; }
  sequence_ = log_ = "";
}
static void check(const char *what, bool ok) { checks++; if (!ok) { printf("FAIL %s\n", what); failures++; } }
static std::string canonical(const char *text) {
  Trigger t; char buf[TRIGGER_TEXT_LEN];
  if (parseTriggerSteps(text, &t) != TRIGGER_OK) return "error";
  printTriggerSteps(&t, buf, sizeof(buf)); return buf;
}

int main() {
  // --- notation
  setup();
  check("canonical", canonical("Double( B1 )>strongsip > long(b2,1500)>release(b3)") == "press(b1,2) > press(strongsip) > long(b2,1500) > release(b3)");
  check("unknown input is kept", canonical("press(gyro)") == "press(gyro)" && !inputPresent("gyro"));
  FILE *f = fopen("test/conditions.txt", "r");
  char line[256]; int lines = 0;
  while (f && fgets(line, sizeof(line), f)) {
    char *expected = strchr(line, '|');
    if ((*line == '#') || !expected) continue;
    *expected++ = 0; expected[strcspn(expected, "\n")] = 0;
    check(line, canonical(line) == (*expected ? expected : "error"));
    lines++;
  }
  check("test/conditions.txt", lines > 20);
  char longest[] = "long(aaaaaaaaaaaaaaa,30000)>long(aaaaaaaaaaaaaaa,30000)>long(aaaaaaaaaaaaaaa,30000)>long(aaaaaaaaaaaaaaa,30000)>long(aaaaaaaaaaaaaaa,30000)";
  check("longest text fits", canonical(longest).size() == strlen(longest) + 4 * 2);

  // --- single press
  setup(); add("b1", "A");
  down("b1", 5); expect("immediate", "+A"); run(500); expect("held", ""); up("b1"); expect("released", " -A");

  setup(); add("b1", "shift", HOLD); add("b2", "a", HOLD);
  down("b1"); tap("b2"); tap("b2"); up("b1"); expect("independent inputs", "+shift +a -a +a -a -shift");

  // --- multiple press
  setup(); add("b1", "one"); add("b1", "one"); add("press(b1,2)", "two"); add("press(b1,3)", "three");
  check("same conditions replace the trigger", triggerCount == 3);
  tap("b1"); expect("single press waits", ""); run(400); expect("then single", "+one -one");
  tap("b1"); tap("b1"); run(500); expect("double", "+two -two");
  tap("b1"); tap("b1"); down("b1", 5); expect("triple needs no waiting", "+three"); up("b1"); log_ = "";
  tap("b1", 80, 600); tap("b1", 80, 600); expect("slow presses are single", "+one -one +one -one");
  down("b1", 390); expect("still waiting", ""); run(50); expect("held longer: not a multiple press", "+one"); up("b1", 500); expect("end", " -one");

  setup(); add("b1", "one"); add("press(b1,3)", "three");
  tap("b1"); tap("b1"); run(500); expect("2 presses, only 1 and 3 used", "+one -one +one -one");
  setup(); add("press(b1,2)", "two");
  tap("b1"); run(500); expect("no action for single press", "");
  tap("b1"); down("b1", 5); expect("double", "+two"); up("b1"); log_ = "";

  // --- long press
  setup(); add("b1", "short"); add("long(b1)", "long", HOLD); add("long(b1,2000)", "xlong");
  tap("b1"); expect("short", "+short -short");
  down("b1", 1500); expect("wait for the longer one", ""); up("b1"); expect("long", "+long -long");
  down("b1", 2100); expect("longest is immediate", "+xlong"); up("b1"); expect("end", " -xlong");
  setup(); add("long(b1)", "long", HOLD);
  down("b1", 1100); expect("long hold", "+long"); up("b1"); expect("end", " -long");
  tap("b1"); expect("too short", "");
  setup(); add("b1", "one"); add("press(b1,2)", "two"); add("long(b1)", "long");
  tap("b1", 80, 500); tap("b1"); tap("b1", 80, 500); down("b1", 1200); up("b1", 500);
  expect("single, double, long", "+one -one +two -two +long -long");

  // --- release
  setup(); add("b1", "press"); add("release(b1)", "release");
  down("b1"); expect("press", "+press"); up("b1"); expect("release", " -press +release -release");

  // --- sequences: "strong sip" versus "strong sip, then up"
  setup(); add("strongsip", "S"); add("strongsip > up", "SU"); add("strongsip>down", "SD");
  down("strongsip", 1500); expect("blocked while sipping", ""); check("expects up", triggerExpects(findInput("up"))); check("not b1", !triggerExpects(findInput("b1")));
  up("strongsip", 700); expect("still blocked", ""); run(100); expect("timeout", "+S -S"); check("nothing expected", !triggerExpects(findInput("up")));
  tap("strongsip", 200, 300); tap("up", 50, 5); expect("up", "+SU -SU"); run(2000); expect("S not executed", "");
  tap("strongsip", 200, 300); tap("down"); expect("down", "+SD -SD"); run(2000); expect("S not executed", "");

  setup(); add("strongsip", "S"); add("strongsip > up", "SU"); add("b1", "B1");
  tap("strongsip"); tap("b1"); expect("other input ends waiting", "+S -S +B1 -B1");
  tap("strongsip"); tap("b2", 80, 800); expect("unused input is ignored", "+S -S");

  setup(); add("press(b1,2) > press(strongsip)", "X"); add("sip", "sip");
  tap("b1"); tap("b1"); tap("sip", 60, 0); tap("strongsip"); expect("weak sip on the way to strong sip", "+X -X");
  tap("b1"); tap("b1", 80, 1000); tap("strongsip"); expect("too late", "");
  tap("sip"); expect("sip alone", "+sip -sip");
  setup(); add("sip", "sip"); add("press(sip,2)", "sip2"); add("strongsip", "S"); add("sip>b1", "sipb1");
  tap("sip", 60, 0); down("strongsip", 5); expect("only strong sip", "+S"); up("strongsip"); run(1000); expect("no late sip", " -S");

  setup(); add("long(b2) > up", "X"); add("b2", "B2"); add("up", "U", HOLD);
  down("b2", 1100); up("b2", 300); tap("up"); expect("long press, then up", "+X -X");
  tap("b2"); tap("up"); expect("short press, then up", "+B2 -B2 +U -U");

  setup(); add("b1 > b2 > b3", "ABC"); add("b1 > b2", "AB"); add("b1", "A");
  tap("b1"); tap("b2"); tap("b3"); expect("3 steps", "+ABC -ABC"); run(1000); expect("nothing else", "");
  tap("b1"); tap("b2", 80, 1000); expect("2 steps", "+AB -AB");
  tap("b1", 80, 1000); expect("1 step", "+A -A");

  setup(); add("press(b1,2)", "double"); add("b1", "single"); add("b1 > b2", "b1b2"); add("b2", "B2");
  tap("b1", 80, 100); tap("b2"); expect("b2 ends the double press waiting", "+b1b2 -b1b2"); run(1000); expect("nothing else", "");
  tap("b1"); tap("b1", 80, 500); tap("b2"); expect("double, b2", "+double -double +B2 -B2");

  setup(); add("b1 > press(b2,2)", "X"); add("b1", "A"); add("b2", "B");
  tap("b1"); tap("b2", 80, 500); expect("wrong gesture: executed as single steps", "+A -A +B -B");
  tap("b1"); tap("b2"); tap("b2"); expect("correct gesture", "+X -X");
  setup(); add("b1 > long(b2)", "X"); add("b1", "A"); add("b2", "B", HOLD);
  tap("b1"); down("b2", 900); expect("no timeout during the next step", ""); run(200); expect("long", "+X"); up("b2"); log_ = "";

  setup(); add("press(b1,3) > long(b1)", "Z", HOLD); add("b1", "A");
  tap("b1"); tap("b1"); tap("b1", 80, 300); down("b1", 1100); expect("same input: triple press, then long", "+Z"); up("b1"); expect("end", " -Z");
  tap("b1", 80, 1500); expect("single", "+A -A");

  // --- held first input
  setup(); add("b1 > b2", "wheel"); add("b1", "A"); add("b2", "B");
  down("b1", 1200); tap("b2"); tap("b2"); expect("repeat the last step", "+wheel -wheel +wheel -wheel"); up("b1", 1000); expect("A was used as modifier", "");
  tap("b2"); expect("afterwards", "+B -B");
  setup(); add("long(b1)", "L"); add("b1", "A"); add("b1 > b2", "X");
  down("b1", 300); tap("b2"); up("b1", 1000); expect("b1 held + b2, although long press of b1 exists", "+X -X");
  setup(); add("b1", "drag", HOLD); add("b1 > up", "X");
  down("b1", 700); expect("wait", ""); run(100); expect("hold action starts while still held", "+drag"); up("b1"); expect("end", " -drag");

  // --- actions which replace the triggers
  setup(); add("b1", "load", LOAD_PROFILE); add("press(b2)", "old", HOLD);
  down("b2"); down("b1", 1000); expect("held actions are released", "+old +load -old"); up("b1"); up("b2"); expect("no action of the new profile", "");
  tap("b1"); expect("new profile", "+NEW -NEW");
  setup(); add("b1", "load", LOAD_PROFILE); add("press(b1,3)", "x"); tap("b1"); tap("b1", 80, 600); expect("reload while repeating", "+load");

  setup(); add("b1", "A"); add("release(b1)", "R");
  pauseTriggers(true); tap("b1"); down("b1"); pauseTriggers(false); up("b1"); expect("paused, and press during the pause is ignored", "");
  down("b1"); pauseTriggers(true); up("b1"); pauseTriggers(false); expect("pause ends actions", "+A -A"); tap("b1"); expect("works again", "+A -A +R -R");

  // --- table
  setup();
  add("b1", "first"); add("b2", "second"); add("b3", "third"); add("b1", "a much longer parameter than before"); check("delete", deleteTrigger("press(b2)") == TRIGGER_OK);
  check("params", !strcmp(triggerParam(0), "a much longer parameter than before") && !strcmp(triggerParam(1), "third") && triggerCount == 2);
  check("delete unknown", deleteTrigger("press(b2)") == TRIGGER_ERR_NOT_FOUND);
  clearTriggers(); for (int i = 0; i < 30000 / 120 && triggerCount < MAX_TRIGGERS; i++) { char b[40]; sprintf(b, "long(b1,%d)", i + 1); if (addTrigger(b, CLICK, 0, std::string(100, 'x').c_str()) != TRIGGER_OK) break; }
  check("parameter memory limit", triggerCount == (TRIGGER_PARAM_BUFFER - 1) / 101);
  check("replace in full memory", addTrigger("long(b1,1)", CLICK, 0, std::string(100, 'y').c_str()) == TRIGGER_OK);
  clearTriggers(); for (int i = 0; i < MAX_TRIGGERS; i++) { char b[40]; sprintf(b, "long(b1,%d)", i + 1); addTrigger(b, CLICK, 0, ""); }
  check("table limit", addTrigger("b2", CLICK, 0, "") == TRIGGER_ERR_FULL && triggerCount == MAX_TRIGGERS);

  // --- debouncing
  setup(); registerInput("b1", "", 0, 20); add("b1", "A"); add("press(b1,2)", "AA");
  raw["b1"] = true; run(5); raw["b1"] = false; run(5); raw["b1"] = true; run(100); raw["b1"] = false; run(5); raw["b1"] = true; run(5); up("b1", 600);
  expect("bouncing contact is one press", "+A -A");
  setup(); renameAbsentInput("sip", "x"); check("present input is not renamed", inputPresent("sip"));
  add("press(foo)", "F"); renameAbsentInput("foo", "bar"); check("rename", canonical("bar") == "press(bar)" && findInput("foo") == INPUT_NONE);

  // --- feedback for sequences
  setup(); add("b1 > b2 > b3", "S"); add("up", "U");
  tap("b1"); tap("b2"); tap("b3"); run(1000); expectSequence("completed", "12D");
  tap("b1"); run(2000); expectSequence("time is over", "1X");
  tap("b1"); tap("up"); run(1000); expectSequence("other input", "1X");
  tap("up"); tap("b3"); run(1000); expectSequence("no sequence", "");
  tap("b1"); clearTriggers(); run(2000); expectSequence("profile was changed", "1");
  setup(); add("strongsip", "A"); add("strongsip > up", "S");
  tap("strongsip"); run(2000); expectSequence("action which was held back is performed", "1");
  setup(); add("b1 > b2", "S");
  down("b1", 300); tap("b2"); tap("b2"); up("b1", 2000); expectSequence("last step is repeated", "1DD");
  down("b1", 3000); expectSequence("held: still waiting", "1"); up("b1", 2000); expectSequence("released", "X");
  setup(); add("long(b1) > release(b1)", "S");
  down("b1", 1500); expectSequence("long press is recognised while holding", "L11"); up("b1", 1000); expectSequence("release", "D");

  // --- feedback for long presses
  setup(); add("b1", "A"); add("long(b1)", "L"); add("long(b1,2500)", "M"); add("long(b1,4000)", "N"); add("long(b2,300)", "O"); add("b3", "P");
  tap("b1", 900); expectSequence("released too early", "");
  down("b1", 995); expectSequence("time has not passed yet", ""); run(10); expectSequence("first long press", "L1");
  run(1000); expectSequence("only once", ""); run(500); expectSequence("second long press", "L2"); up("b1"); expect("second one is performed", "+M -M");
  sequence_ = ""; tap("b1", 5000); expectSequence("all long presses", "L1L2L3");
  tap("b3", 5000); expectSequence("input without long press", "");
  tap("b2", 1000); tap("b2", 1000); expectSequence("again for every press", "L1L1");
  pauseTriggers(true); tap("b1", 5000); expectSequence("learn mode", ""); pauseTriggers(false);
  setup(); add("long(b1)", "L"); add("long(b1) > b2", "S"); add("long(b1,1000)", "T");
  tap("b1", 1500); run(1000); expectSequence("same time is indicated once", "L11");
  setup(); add("b1 > long(b2,500)", "S"); add("b1 > long(b2,1500)", "T"); add("long(b2)", "L");
  tap("b1"); tap("b2", 2000); expectSequence("long press as continuation", "1L1L2D");
  tap("b1"); tap("b2", 200); run(1000); expectSequence("released too early: cancelled", "1X");

  // --- random input must never leave anything pressed
  setup(); srand(1);
  const char *ids[] = {"b1", "b2", "up", "sip", "strongsip"};
  add("b1", "1", HOLD); add("press(b1,2)", "2", HOLD); add("long(b1)", "3", HOLD); add("b1 > up", "4", HOLD); add("b1 > up > b2", "5", HOLD);
  add("b2", "6", HOLD); add("strongsip > up", "7", HOLD); add("strongsip", "8", HOLD); add("sip", "9", HOLD); add("release(b2)", "R"); add("up", "U", HOLD); add("press(b1,3) > long(b1)", "Z", HOLD);
  for (int i = 0; i < 20000; i++) { const char *id = ids[rand() % 5]; raw[id] = !raw[id]; run(5 + (rand() % 60) * (rand() % 12)); }
  for (auto &r : raw) r.second = false;
  run(5000);
  std::map<std::string, int> balance; bool ok = true; size_t pos = 0; long n = 0;
  while (pos < log_.size()) { size_t e = log_.find(' ', pos); if (e == std::string::npos) e = log_.size(); if (e > pos) { int &b = balance[log_.substr(pos + 1, e - pos - 1)]; b += log_[pos] == '+' ? 1 : -1; if (b < 0 || b > 1) ok = false; n++; } pos = e + 1; }
  for (auto &b : balance) if (b.second) ok = false;
  check("every action was ended exactly once", ok && n > 10000 && balance.size() >= 11);

  // --- pressure
  PressureDetector p; PressureThresholds t = {400, 600, 10, 800}; std::string s;
  auto feed = [&](int value, int cycles) { for (int i = 0; i < cycles; i++) { p.update(value, t); std::string c = p.strongSip ? "S" : p.strongPuff ? "P" : p.sip ? "s" : p.puff ? "p" : "."; if (s.empty() || s.substr(s.size() - 1) != c) s += c; } };
  feed(512, 20); feed(350, 40); feed(512, 40); check("sip", s == ".s."); s = "";
  feed(650, 3); feed(512, 40); check("very short puff is reported", s == ".p."); s = "";
  for (int v = 512; v > 0; v -= 20) { feed(v, 1); }
  feed(1, 100); check("fast strong sip without normal sip", s == ".S"); s = "";
  feed(512, 20); feed(650, 20); feed(512, 60); check("overshoot after strong sip is ignored", s == "S."); s = "";
  feed(350, 40); feed(5, 40); feed(512, 200); check("slow strong sip: sip ends before", s == ".sS."); s = "";
  feed(900, 40); feed(512, 20); feed(900, 40); feed(512, 200); check("double strong puff", s == "P.P."); s = "";
  feed(900, 40); feed(650, 40); check("still strong until released", s == "P"); check("busy", p.busy()); feed(512, 200); check("idle", !p.busy());

  printf("%d checks, %d failures\n", checks, failures);
  return failures ? 1 : 0;
}
