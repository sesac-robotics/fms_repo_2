#include "appsrc_input.hpp"
#include <cassert>
#include <unistd.h>
struct Check {AppInput* feeder;guint received=0;};
static GstPadProbeReturn check(GstPad*,GstPadProbeInfo* info,gpointer data){
    auto* test=static_cast<Check*>(data);auto* buffer=GST_PAD_PROBE_INFO_BUFFER(info);
    InputFrame frame{};assert(test->feeder->lookup(GST_BUFFER_PTS(buffer),frame));
    assert(frame.epoch==7 && frame.sequence==42 && frame.camera_id==123);
    assert(frame.capture_ns==456 && frame.receive_ns==789);
    assert(frame.pts==43000000 && gst_buffer_get_size(buffer)==4);
    ++test->received;return GST_PAD_PROBE_OK;
}
int main(int argc,char** argv){
    gst_init(&argc,&argv);GError* error=nullptr;
    auto* pipeline=gst_parse_launch("appsrc name=input caps=application/octet-stream max-buffers=1 leaky-type=downstream block=false ! identity name=probe ! fakesink sync=false",&error);
    assert(pipeline&&!error);auto* source=gst_bin_get_by_name(GST_BIN(pipeline),"input");
    auto* probe=gst_bin_get_by_name(GST_BIN(pipeline),"probe");auto* pad=gst_element_get_static_pad(probe,"src");
    int pair[2];assert(socketpair(AF_UNIX,SOCK_STREAM,0,pair)==0);
    {
        AppInput feeder(source,pair[1],7);Check checked{&feeder};
        gst_pad_add_probe(pad,GST_PAD_PROBE_TYPE_BUFFER,check,&checked,nullptr);
        gst_element_set_state(pipeline,GST_STATE_PLAYING);feeder.start();
        guint64 header[]={AppInput::magic,7,42,123,456,789,4};
        assert(write(pair[0],header,sizeof(header))==sizeof(header));assert(write(pair[0],"JPEG",4)==4);
        shutdown(pair[0],SHUT_WR);
        auto* bus=gst_element_get_bus(pipeline);
        auto* msg=gst_bus_timed_pop_filtered(bus,2*GST_SECOND,(GstMessageType)(GST_MESSAGE_EOS|GST_MESSAGE_ERROR));
        assert(msg&&GST_MESSAGE_TYPE(msg)==GST_MESSAGE_EOS);assert(checked.received==1);
        gst_message_unref(msg);gst_object_unref(bus);gst_element_set_state(pipeline,GST_STATE_NULL);
    }
    close(pair[0]);close(pair[1]);gst_object_unref(pad);gst_object_unref(probe);gst_object_unref(source);gst_object_unref(pipeline);
}
