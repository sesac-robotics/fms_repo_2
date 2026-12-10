#include "appsrc_input.hpp"
#include <cassert>
#include <iostream>
static GstPadProbeReturn observe(GstPad*,GstPadProbeInfo* i,gpointer p){
 InputFrame f{};auto* b=GST_PAD_PROBE_INFO_BUFFER(i);
 assert(static_cast<AppInput*>(p)->lookup(GST_BUFFER_PTS(b),f));
 assert(f.camera_id==123&&f.capture_ns==456&&f.receive_ns==789);
 std::cout<<"mapped "<<f.sequence<<" "<<gst_buffer_get_size(b)<<std::endl;
 return GST_PAD_PROBE_OK;
}
int main(int argc,char** argv){
 gst_init(&argc,&argv);GError* e=nullptr;
 auto* pipeline=gst_parse_launch("appsrc name=input caps=image/jpeg max-buffers=1 leaky-type=downstream block=false ! identity name=probe ! fakesink sync=false",&e);assert(pipeline&&!e);
 auto* source=gst_bin_get_by_name(GST_BIN(pipeline),"input");
 auto* identity=gst_bin_get_by_name(GST_BIN(pipeline),"probe");auto* pad=gst_element_get_static_pad(identity,"src");
 {AppInput feeder(source,std::atoi(std::getenv("PFV2_FRAME_FD")),7);
 gst_pad_add_probe(pad,GST_PAD_PROBE_TYPE_BUFFER,observe,&feeder,nullptr);
 gst_element_set_state(pipeline,GST_STATE_PLAYING);feeder.start();
 auto* bus=gst_element_get_bus(pipeline);auto* message=gst_bus_timed_pop_filtered(bus,2*GST_SECOND,(GstMessageType)(GST_MESSAGE_EOS|GST_MESSAGE_ERROR));
 assert(message&&GST_MESSAGE_TYPE(message)==GST_MESSAGE_EOS&&feeder.accepted==1);
 gst_element_set_state(pipeline,GST_STATE_NULL);gst_message_unref(message);gst_object_unref(bus);}
 gst_object_unref(pad);gst_object_unref(identity);gst_object_unref(source);gst_object_unref(pipeline);
}
