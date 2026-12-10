// Dependency-free HTTP service exposing the focus/shutter interlock.
//
// Endpoints:
//   GET  /                      single-page interlock console (embedded HTML)
//   GET  /api/status            current machine state and fine-grid metrics
//   POST /api/command           {"cmd":"light_on|stop|reset", ...}
//   POST /api/config            {"P":..,"h":[l,r,b,t],"limits":{..}}
//
// Every mutating request is validated before touching the machine: illegal
// values are rejected with HTTP 400 and the prior state is preserved.
// Solver work happens synchronously and returns within the 2 s budget.
#include "interlock.hpp"
#include "solver.hpp"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cctype>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <sstream>
#include <string>
#include <vector>

namespace {

std::string jsonEscape(const std::string& s) {
    std::string out;
    out.reserve(s.size() + 8);
    for (char ch : s) {
        switch (ch) {
            case '"':  out += "\\\""; break;
            case '\\': out += "\\\\"; break;
            case '\n': out += "\\n";  break;
            case '\r': out += "\\r";  break;
            case '\t': out += "\\t";  break;
            default:
                if (static_cast<unsigned char>(ch) < 0x20) {
                    char buf[8];
                    std::snprintf(buf, sizeof(buf), "\\u%04x",
                                  static_cast<unsigned char>(ch));
                    out += buf;
                } else {
                    out += ch;
                }
        }
    }
    return out;
}

// Small recursive-descent JSON parser covering the request bodies used here.
// Values are kept as a lightweight variant tree; only the fields the service
// reads are exposed (numbers, strings, arrays of numbers, nested objects).
class JsonValue {
public:
    enum class Type { Null, Bool, Number, String, Array, Object };
    Type type = Type::Null;
    bool boolean = false;
    double number = 0.0;
    std::string str;
    std::vector<JsonValue> arr;
    std::vector<std::pair<std::string, JsonValue>> obj;

    const JsonValue* find(const std::string& key) const {
        for (const auto& kv : obj)
            if (kv.first == key) return &kv.second;
        return nullptr;
    }
};

class JsonParser {
public:
    explicit JsonParser(const std::string& s) : s_(s) {}

    bool parse(JsonValue& root) {
        skipWs();
        if (!parseValue(root)) return false;
        skipWs();
        return pos_ == s_.size();
    }

private:
    const std::string& s_;
    size_t pos_ = 0;

    void skipWs() {
        while (pos_ < s_.size() &&
               std::isspace(static_cast<unsigned char>(s_[pos_])))
            ++pos_;
    }
    bool parseValue(JsonValue& v) {
        skipWs();
        if (pos_ >= s_.size()) return false;
        const char c = s_[pos_];
        if (c == '{') return parseObject(v);
        if (c == '[') return parseArray(v);
        if (c == '"') {
            v.type = JsonValue::Type::String;
            return parseString(v.str);
        }
        if (c == 't' || c == 'f') return parseBool(v);
        if (c == 'n') return parseNull(v);
        return parseNumber(v);
    }
    bool parseObject(JsonValue& v) {
        v.type = JsonValue::Type::Object;
        ++pos_; // {
        skipWs();
        if (pos_ < s_.size() && s_[pos_] == '}') { ++pos_; return true; }
        for (;;) {
            skipWs();
            if (pos_ >= s_.size() || s_[pos_] != '"') return false;
            std::string key;
            if (!parseString(key)) return false;
            skipWs();
            if (pos_ >= s_.size() || s_[pos_] != ':') return false;
            ++pos_;
            JsonValue child;
            if (!parseValue(child)) return false;
            v.obj.emplace_back(std::move(key), std::move(child));
            skipWs();
            if (pos_ >= s_.size()) return false;
            if (s_[pos_] == ',') { ++pos_; continue; }
            if (s_[pos_] == '}') { ++pos_; return true; }
            return false;
        }
    }
    bool parseArray(JsonValue& v) {
        v.type = JsonValue::Type::Array;
        ++pos_; // [
        skipWs();
        if (pos_ < s_.size() && s_[pos_] == ']') { ++pos_; return true; }
        for (;;) {
            JsonValue child;
            if (!parseValue(child)) return false;
            v.arr.push_back(std::move(child));
            skipWs();
            if (pos_ >= s_.size()) return false;
            if (s_[pos_] == ',') { ++pos_; continue; }
            if (s_[pos_] == ']') { ++pos_; return true; }
            return false;
        }
    }
    bool parseString(std::string& out) {
        if (s_[pos_] != '"') return false;
        ++pos_;
        while (pos_ < s_.size() && s_[pos_] != '"') {
            if (s_[pos_] == '\\' && pos_ + 1 < s_.size()) {
                const char e = s_[pos_ + 1];
                switch (e) {
                    case 'n': out += '\n'; break;
                    case 't': out += '\t'; break;
                    case 'r': out += '\r'; break;
                    default:  out += e;    break;
                }
                pos_ += 2;
            } else {
                out += s_[pos_++];
            }
        }
        if (pos_ >= s_.size()) return false;
        ++pos_; // closing quote
        return true;
    }
    bool parseNumber(JsonValue& v) {
        const size_t start = pos_;
        if (s_[pos_] == '-' || s_[pos_] == '+') ++pos_;
        bool any = false;
        while (pos_ < s_.size()) {
            const char c = s_[pos_];
            if ((c >= '0' && c <= '9') || c == '.' || c == 'e' ||
                c == 'E' || c == '+' || c == '-') {
                ++pos_;
                any = true;
            } else {
                break;
            }
        }
        if (!any) return false;
        try {
            v.number = std::stod(s_.substr(start, pos_ - start));
        } catch (...) {
            return false;
        }
        v.type = JsonValue::Type::Number;
        return true;
    }
    bool parseBool(JsonValue& v) {
        if (s_.compare(pos_, 4, "true") == 0) {
            pos_ += 4; v.type = JsonValue::Type::Bool; v.boolean = true;
            return true;
        }
        if (s_.compare(pos_, 5, "false") == 0) {
            pos_ += 5; v.type = JsonValue::Type::Bool; v.boolean = false;
            return true;
        }
        return false;
    }
    bool parseNull(JsonValue& v) {
        if (s_.compare(pos_, 4, "null") == 0) {
            pos_ += 4; v.type = JsonValue::Type::Null;
            return true;
        }
        return false;
    }
};

std::string statusJson(const interlock::InterlockStatus& s, bool ok,
                       const std::string& message) {
    const auto& c = s.config;
    std::ostringstream o;
    o << "{";
    o << "\"ok\":" << (ok ? "true" : "false") << ",";
    o << "\"message\":\"" << jsonEscape(message) << "\",";
    o << "\"state\":\"" << interlock::stateName(s.state) << "\",";
    o << "\"shutterOpen\":" << (s.state == interlock::State::Lasing ? "true" : "false") << ",";
    o << "\"lockedC\":" << s.lockedC << ",";
    o << "\"peak\":" << s.peak << ",";
    o << "\"sigma\":" << s.sigma << ",";
    o << "\"cOptimal\":" << s.cOptimal << ",";
    o << "\"sigmaOptimal\":" << s.sigmaOptimal << ",";
    o << "\"peakOk\":" << (s.peakOk ? "true" : "false") << ",";
    o << "\"sigmaOk\":" << (s.sigmaOk ? "true" : "false") << ",";
    o << "\"solved\":" << (s.solved ? "true" : "false") << ",";
    o << "\"coarsePeak\":" << s.coarsePeak << ",";
    o << "\"coarseSigma\":" << s.coarseSigma << ",";
    o << "\"solveWallSec\":" << s.solveWallSec << ",";
    o << "\"newtonIter\":" << s.newtonIter << ",";
    o << "\"cgIter\":" << s.cgIter << ",";
    o << "\"peakBytes\":" << s.peakBytes << ",";
    o << "\"P\":" << c.params.P << ",";
    o << "\"h\":[" << c.params.h[0] << "," << c.params.h[1] << ","
      << c.params.h[2] << "," << c.params.h[3] << "],";
    o << "\"limits\":{\"peak\":" << c.limits.peak
      << ",\"sigma\":" << c.limits.sigma << "},";
    o << "\"grid\":{\"coarse\":" << c.coarseN
      << ",\"fine\":" << c.fineN << "},";
    o << "\"lastEvent\":\"" << jsonEscape(s.lastEvent) << "\",";
    o << "\"lastError\":\"" << jsonEscape(s.lastError) << "\"";
    o << "}";
    return o.str();
}

#include "console_html.hpp"

extern const char* kConsoleHtml;

void writeAll(int fd, const std::string& data) {
    size_t off = 0;
    while (off < data.size()) {
        ssize_t w = ::send(fd, data.data() + off, data.size() - off, 0);
        if (w <= 0) return;
        off += static_cast<size_t>(w);
    }
}

void respond(int fd, int code, const std::string& contentType,
             const std::string& body) {
    const char* reason = (code == 200) ? "OK" :
                         (code == 400) ? "Bad Request" :
                         (code == 404) ? "Not Found" : "Internal Server Error";
    std::ostringstream h;
    h << "HTTP/1.1 " << code << " " << reason << "\r\n"
      << "Content-Type: " << contentType << "\r\n"
      << "Content-Length: " << body.size() << "\r\n"
      << "Cache-Control: no-store\r\n"
      << "Connection: close\r\n\r\n";
    writeAll(fd, h.str());
    writeAll(fd, body);
}

// ---- Crash/restart persistence ------------------------------------------------
// A JSON snapshot is written atomically (tmp + rename) after every accepted
// state change so a restart re-reads the operational state via the
// deterministic Interlock::loadSnapshot() path (field recomputed, limits
// re-judged; LOCKOUT never self-clears).
void persist(const std::string& path, const interlock::Interlock& machine) {
    if (path.empty()) return;
    const std::string tmp = path + ".tmp";
    FILE* fp = std::fopen(tmp.c_str(), "w");
    if (!fp) return;
    const std::string data = machine.snapshot();
    if (std::fwrite(data.data(), 1, data.size(), fp) != data.size()) {
        std::fclose(fp);
        std::remove(tmp.c_str());
        return;
    }
    std::fflush(fp);
    std::fclose(fp);
    if (std::rename(tmp.c_str(), path.c_str()) != 0)
        std::remove(tmp.c_str());
}

bool restore(const std::string& path, interlock::Interlock& machine) {
    if (path.empty()) return false;
    FILE* fp = std::fopen(path.c_str(), "r");
    if (!fp) return false;
    std::string body;
    char chunk[1024];
    while (size_t r = std::fread(chunk, 1, sizeof(chunk), fp))
        body.append(chunk, r);
    std::fclose(fp);
    if (body.empty()) return false;
    std::string err;
    if (!machine.loadSnapshot(body, err)) {
        std::fprintf(stderr, "state restore skipped: %s\n", err.c_str());
        return false;
    }
    return true;
}

} // namespace

int main(int argc, char** argv) {
    int port = 8080;
    std::string statePath;
    for (int k = 1; k < argc; ++k) {
        if (!std::strcmp(argv[k], "--port") && k + 1 < argc)
            port = std::atoi(argv[++k]);
        else if (!std::strcmp(argv[k], "--state") && k + 1 < argc)
            statePath = argv[++k];
    }

    interlock::InterlockConfig cfg;
    cfg.coarseN = 64;
    cfg.fineN = 128;
    cfg.params.P = 14.0;
    cfg.params.h = {8.0, 8.0, 8.0, 8.0};
    cfg.limits = {1.92, 0.035};
    interlock::Interlock machine(cfg);
    if (restore(statePath, machine))
        std::fprintf(stderr, "restored interlock state from %s\n",
                     statePath.c_str());

    const int srv = ::socket(AF_INET, SOCK_STREAM, 0);
    if (srv < 0) { std::perror("socket"); return 1; }
    int yes = 1;
    ::setsockopt(srv, SOL_SOCKET, SO_REUSEADDR, &yes, sizeof(yes));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(srv, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) < 0) {
        std::perror("bind"); return 1;
    }
    if (::listen(srv, 16) < 0) { std::perror("listen"); return 1; }
    std::fprintf(stderr,
                 "thermal interlock service on :%d (solver: %s)\n",
                 port, interlock::version().c_str());

    std::mutex mtx;
    for (;;) {
        sockaddr_in cli{};
        socklen_t cl = sizeof(cli);
        const int cfd = ::accept(srv, reinterpret_cast<sockaddr*>(&cli), &cl);
        if (cfd < 0) {
            if (errno == EINTR) continue;
            std::perror("accept");
            continue;
        }
        // 2 s solver budget; give the socket a little headroom.
        timeval tv{3, 0};
        ::setsockopt(cfd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
        ::setsockopt(cfd, SOL_SOCKET, SO_SNDTIMEO, &tv, sizeof(tv));

        char buf[8192];
        const ssize_t n = ::recv(cfd, buf, sizeof(buf) - 1, 0);
        if (n <= 0) { ::close(cfd); continue; }
        buf[n] = '\0';
        const std::string req(buf, static_cast<size_t>(n));

        std::string method, path;
        {
            std::istringstream first(req);
            first >> method >> path;
        }

        auto bodyPos = req.find("\r\n\r\n");
        const std::string body =
            (bodyPos == std::string::npos) ? "" : req.substr(bodyPos + 4);

        if (method == "GET" && (path == "/" || path == "/index.html")) {
            respond(cfd, 200, "text/html; charset=utf-8", kConsoleHtml);
            ::close(cfd);
            continue;
        }
        if (method == "GET" && path == "/api/status") {
            std::lock_guard<std::mutex> lk(mtx);
            const auto& s = machine.status();
            respond(cfd, 200, "application/json",
                    statusJson(s, true, s.lastEvent));
            ::close(cfd);
            continue;
        }

        if (method == "POST" &&
            (path == "/api/command" || path == "/api/config")) {
            JsonParser jp(body);
            JsonValue root;
            if (!jp.parse(root) ||
                root.type != JsonValue::Type::Object) {
                respond(cfd, 400, "application/json",
                        "{\"ok\":false,\"message\":\"malformed JSON body\"}");
                ::close(cfd);
                continue;
            }
            std::lock_guard<std::mutex> lk(mtx);
            std::string err;
            bool ok = false;
            bool touched = false;

            if (path == "/api/command") {
                const JsonValue* cmdv = root.find("cmd");
                if (!cmdv || cmdv->type != JsonValue::Type::String) {
                    respond(cfd, 400, "application/json",
                            "{\"ok\":false,\"message\":\"missing 'cmd'\"}");
                    ::close(cfd);
                    continue;
                }
                const std::string& cmd = cmdv->str;
                if (cmd == "light_on") ok = machine.lightOn(err);
                else if (cmd == "stop") ok = machine.stop(err);
                else if (cmd == "reset") ok = machine.reset(err);
                else {
                    respond(cfd, 400, "application/json",
                            "{\"ok\":false,\"message\":\"unknown command\"}");
                    ::close(cfd);
                    continue;
                }
                touched = true;
            } else {
                // Partial config updates: only provided fields change.
                if (const JsonValue* pv = root.find("P")) {
                    if (pv->type != JsonValue::Type::Number) {
                        respond(cfd, 400, "application/json",
                                "{\"ok\":false,\"message\":\"P must be numeric\"}");
                        ::close(cfd);
                        continue;
                    }
                    ok = machine.updateP(pv->number, err);
                    touched = true;
                }
                if (const JsonValue* hv = root.find("h")) {
                    if (hv->type != JsonValue::Type::Array || hv->arr.size() != 4 ||
                        hv->arr[0].type != JsonValue::Type::Number) {
                        respond(cfd, 400, "application/json",
                                "{\"ok\":false,\"message\":\"h must be [l,r,b,t]\"}");
                        ::close(cfd);
                        continue;
                    }
                    interlock::SideH h;
                    for (int k = 0; k < 4; ++k) h[k] = hv->arr[k].number;
                    const bool part = machine.updateH(h, err);
                    ok = touched ? (ok && part) : part;
                    touched = true;
                }
                if (const JsonValue* lv = root.find("limits")) {
                    if (lv->type != JsonValue::Type::Object) {
                        respond(cfd, 400, "application/json",
                                "{\"ok\":false,\"message\":\"limits must be an object\"}");
                        ::close(cfd);
                        continue;
                    }
                    interlock::Limits cur = machine.status().config.limits;
                    if (const JsonValue* pk = lv->find("peak")) {
                        if (pk->type != JsonValue::Type::Number) {
                            respond(cfd, 400, "application/json",
                                    "{\"ok\":false,\"message\":\"limits.peak must be numeric\"}");
                            ::close(cfd);
                            continue;
                        }
                        cur.peak = pk->number;
                    }
                    if (const JsonValue* sk = lv->find("sigma")) {
                        if (sk->type != JsonValue::Type::Number) {
                            respond(cfd, 400, "application/json",
                                    "{\"ok\":false,\"message\":\"limits.sigma must be numeric\"}");
                            ::close(cfd);
                            continue;
                        }
                        cur.sigma = sk->number;
                    }
                    const bool part = machine.updateLimits(cur, err);
                    ok = touched ? (ok && part) : part;
                    touched = true;
                }
                if (!touched) {
                    respond(cfd, 400, "application/json",
                            "{\"ok\":false,\"message\":\"no configurable fields present\"}");
                    ::close(cfd);
                    continue;
                }
            }
            const auto& s = machine.status();
            // Persist on every effective change, including a LOCKOUT latch
            // (which is reported as HTTP 400 but is a real state transition).
            persist(statePath, machine);
            respond(cfd, ok ? 200 : 400, "application/json",
                    statusJson(s, ok, ok ? s.lastEvent : (err.empty() ? s.lastError : err)));
            ::close(cfd);
            continue;
        }

        respond(cfd, 404, "application/json",
                "{\"ok\":false,\"message\":\"not found\"}");
        ::close(cfd);
    }
}
