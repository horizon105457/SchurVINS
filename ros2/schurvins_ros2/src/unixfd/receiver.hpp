#pragma once
// Reused from the public camera-api one-frame example; same bounded control query.
#include <rkrobot/camera1.h>
#include <rkrobot/frame-meta.h>
#include <gst/gst.h>
#include <cstring>
#include <stdexcept>
#include <string>
inline void require(bool ok, const char* message) { if (!ok) throw std::runtime_error(message); }
struct Pipeline {
    GstElement *value = gst_pipeline_new("camera-consumer");
    ~Pipeline() { gst_element_set_state(value, GST_STATE_NULL); gst_object_unref(value); }
    GstElement *add(const char *factory) {
        auto *element = gst_element_factory_make(factory, nullptr);
        require(element, "required GStreamer receiver factory absent");
        gst_bin_add(GST_BIN(value), element);
        return element;
    }
};

// One bounded control query before starting the streaming pipeline. No control
// RPC, extra thread or shadow queue is added to the per-frame path.
struct Status {
    GDBusConnection *peer = nullptr;
    RkrobotCamera1 *proxy = nullptr;
    GVariant *value = nullptr;
    ~Status() {
        g_clear_pointer(&value, g_variant_unref);
        g_clear_object(&proxy); g_clear_object(&peer);
    }
    void load(const char *path) {
        struct Connect {
            GMainLoop *loop = g_main_loop_new(nullptr, FALSE);
            GCancellable *cancel = g_cancellable_new();
            GDBusConnection *peer = nullptr;
            GError *error = nullptr;
            guint timer = 0;
            ~Connect() {
                if (timer) g_source_remove(timer);
                g_clear_error(&error); g_clear_object(&peer);
                g_object_unref(cancel); g_main_loop_unref(loop);
            }
        } c;
        gchar *escaped = g_dbus_address_escape_value(path);
        std::string address = std::string("unix:path=") + escaped; g_free(escaped);
        c.timer = g_timeout_add(1500, +[](gpointer p) -> gboolean {
            auto *c = static_cast<Connect *>(p); c->timer = 0;
            g_cancellable_cancel(c->cancel); return G_SOURCE_REMOVE;
        }, &c);
        g_dbus_connection_new_for_address(address.c_str(), G_DBUS_CONNECTION_FLAGS_AUTHENTICATION_CLIENT,
            nullptr, c.cancel, +[](GObject *, GAsyncResult *result, gpointer p) {
                auto *c = static_cast<Connect *>(p);
                c->peer = g_dbus_connection_new_for_address_finish(result, &c->error);
                g_main_loop_quit(c->loop);
            }, &c);
        g_main_loop_run(c.loop);
        if (c.timer) { g_source_remove(c.timer); c.timer = 0; }
        if (!c.peer) throw std::runtime_error(c.error ? c.error->message : "control connection failed");
        peer = c.peer; c.peer = nullptr;
        g_dbus_connection_set_exit_on_close(peer, FALSE);
        proxy = rkrobot_camera1_proxy_new_sync(peer,
            static_cast<GDBusProxyFlags>(G_DBUS_PROXY_FLAGS_DO_NOT_LOAD_PROPERTIES |
                                        G_DBUS_PROXY_FLAGS_DO_NOT_CONNECT_SIGNALS),
            nullptr, RKROBOT_CAMERA_OBJECT_PATH, nullptr, &c.error);
        if (!proxy || !rkrobot_camera1_call_get_status_sync(proxy, G_DBUS_CALL_FLAGS_NONE, 1500,
                &value, nullptr, &c.error))
            throw std::runtime_error(c.error ? c.error->message : "GetStatus failed");
        guint version = 0; const char *availability = nullptr;
        require(g_variant_lookup(value, "api_version", "u", &version) && version == 1 &&
            g_variant_lookup(value, "availability", "&s", &availability) && !std::strcmp(availability, "ready"),
            "camera status incompatible or instance not ready");
    }
};
