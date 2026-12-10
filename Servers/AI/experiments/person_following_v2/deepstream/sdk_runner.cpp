// Offline native tracker metadata seam. Launch must name nvinfer "pgie" and
// nvtracker "tracker". No OSNet, target lock or controller runs in this binary.
#include <gst/gst.h>
#include "gstnvdsmeta.h"
#include "gst-nvevent.h"
#include <fstream>
#include <iostream>
#include <cstring>
#include <cmath>
#include <mutex>
#include <chrono>
#include <map>
#include <tuple>

#include "sdk_push.hpp"
#include "appsrc_input.hpp"
#include <memory>
struct Provenance { guint source; gint frame; guint64 pts; guint index; };
struct Evidence { NvDsObjectMeta* object; NvBbox_Coords box; };
using Clock=std::chrono::steady_clock;
struct Run { GMainLoop* loop; std::ofstream out; bool failed=false, eos=false, timedout=false; guint frames=0; AppInput* input=nullptr; std::mutex mutex;
    std::map<std::tuple<guint,gint,guint64>,guint64> ingress_ns;
    std::map<guint64,guint64> decoded_ns;
    std::map<std::tuple<guint,gint,guint64>,Clock::time_point> arrivals;
    std::map<std::tuple<guint,gint,guint64>,std::map<guint,Evidence>> evidence;
    unsigned long long epoch=0; guint mux_width=0,mux_height=0; LatestPush push{std::getenv("PFV2_PUSH_FD")?std::atoi(std::getenv("PFV2_PUSH_FD")):-1}; std::string mode="normal"; };
static NvDsMetaType type_id() { return nvds_get_user_meta_type((gchar*)"FMS.CURRENT_DETECTION.V1"); }
static guint64 monotonic_ns(){ timespec t;clock_gettime(CLOCK_MONOTONIC,&t);return guint64(t.tv_sec)*1000000000ULL+t.tv_nsec; }
static GstPadProbeReturn decoded(GstPad*,GstPadProbeInfo* info,gpointer data){
    auto* run=static_cast<Run*>(data);std::lock_guard<std::mutex> guard(run->mutex);
    auto* buffer=GST_PAD_PROBE_INFO_BUFFER(info);
    if(buffer && GST_BUFFER_PTS(buffer)!=GST_CLOCK_TIME_NONE){
        if(run->decoded_ns.size()>8){run->failed=true;return GST_PAD_PROBE_DROP;}
        run->decoded_ns[GST_BUFFER_PTS(buffer)]=monotonic_ns();
    }return GST_PAD_PROBE_OK;
}
static void decoded_pad(GstElement*,GstPad* pad,gpointer data){
    auto* caps=gst_pad_query_caps(pad,nullptr);
    if(caps && gst_caps_get_size(caps)>0 && g_str_has_prefix(gst_structure_get_name(gst_caps_get_structure(caps,0)),"video/"))
        gst_pad_add_probe(pad,GST_PAD_PROBE_TYPE_BUFFER,decoded,data,nullptr);
    if(caps)gst_caps_unref(caps);
}
static GstPadProbeReturn ingress(GstPad*,GstPadProbeInfo* info,gpointer data){
    auto* run=static_cast<Run*>(data);std::lock_guard<std::mutex> guard(run->mutex);
    auto* batch=gst_buffer_get_nvds_batch_meta(GST_PAD_PROBE_INFO_BUFFER(info));
    if(!batch){run->failed=true;return GST_PAD_PROBE_DROP;}
    for(auto* f=batch->frame_meta_list;f;f=f->next){
        auto* frame=static_cast<NvDsFrameMeta*>(f->data);
        run->ingress_ns[{frame->source_id,frame->frame_num,frame->buf_pts}]=monotonic_ns();
    }return GST_PAD_PROBE_OK;
}
static GstPadProbeReturn events(GstPad* pad,GstPadProbeInfo* info,gpointer) {
    auto* event=GST_PAD_PROBE_INFO_EVENT(info);
    if(event) {
        auto* parent=gst_pad_get_parent_element(pad);
        guint source_id=0; bool has_source=false;
        switch(static_cast<GstNvEventType>(GST_EVENT_TYPE(event))) {
            case GST_NVEVENT_PAD_ADDED: gst_nvevent_parse_pad_added(event,&source_id);has_source=true;break;
            case GST_NVEVENT_PAD_DELETED: gst_nvevent_parse_pad_deleted(event,&source_id);has_source=true;break;
            case GST_NVEVENT_STREAM_EOS: gst_nvevent_parse_stream_eos(event,&source_id);has_source=true;break;
            default: break;
        }
        std::cerr<<"PROBE_EVENT element="<<(parent?GST_ELEMENT_NAME(parent):"unknown")
                 <<" pad="<<GST_PAD_NAME(pad)<<" name="<<GST_EVENT_TYPE_NAME(event)
                 <<" source="<<(has_source?std::to_string(source_id):"none")<<"\n";
        if(parent)gst_object_unref(parent);
    }
    return GST_PAD_PROBE_OK;
}
static gpointer copy_tag(gpointer data,gpointer) {
    auto* meta=static_cast<NvDsUserMeta*>(data);
    return g_memdup2(meta->user_meta_data,sizeof(Provenance));
}
static void release_tag(gpointer data,gpointer) {
    auto* meta=static_cast<NvDsUserMeta*>(data); g_free(meta->user_meta_data);
}
static GstPadProbeReturn before(GstPad*,GstPadProbeInfo* info,gpointer data) {
    auto* run=static_cast<Run*>(data);
    std::lock_guard<std::mutex> guard(run->mutex);
    auto* batch=gst_buffer_get_nvds_batch_meta(GST_PAD_PROBE_INFO_BUFFER(info));
    if(!batch) { run->failed=true; return GST_PAD_PROBE_DROP; }
    for(auto* f=batch->frame_meta_list;f;f=f->next) {
        auto* frame=static_cast<NvDsFrameMeta*>(f->data); guint index=0;
        if(!frame->bInferDone || frame->buf_pts==GST_CLOCK_TIME_NONE || frame->frame_num<0) {
            run->failed=true;return GST_PAD_PROBE_DROP;
        }
        run->arrivals[{frame->source_id,frame->frame_num,frame->buf_pts}]=Clock::now();
        auto key=std::make_tuple(frame->source_id,frame->frame_num,frame->buf_pts);
        bool empty=run->mode=="empty" && frame->frame_num>=8 && frame->frame_num<16;
        if(empty) {
            for(auto* p=frame->obj_meta_list;p;) {
                auto* next=p->next;nvds_remove_obj_meta_from_frame(frame,static_cast<NvDsObjectMeta*>(p->data));p=next;
            }
        }
        run->evidence[key]={};
        run->out<<"{\"type\":\"detector_input\",\"stream\":"<<frame->source_id<<",\"frame\":"<<frame->frame_num
                <<",\"pts_ns\":"<<frame->buf_pts<<",\"empty_injected\":"<<(empty?"true":"false")<<",\"detections\":[";
        for(auto* p=frame->obj_meta_list;p;p=p->next,++index) {
            auto* object=static_cast<NvDsObjectMeta*>(p->data);
            auto* user=nvds_acquire_user_meta_from_pool(batch);
            if(!user) {run->failed=true;return GST_PAD_PROBE_DROP;}
            user->user_meta_data=g_malloc0(sizeof(Provenance));
            auto* tag=static_cast<Provenance*>(user->user_meta_data);
            *tag={frame->source_id,frame->frame_num,frame->buf_pts,index};
            if(run->mode=="stale" && frame->frame_num>=8 && frame->frame_num<12) --tag->frame;
            run->evidence[key][index]={object,object->detector_bbox_info.org_bbox_coords};
            user->base_meta.meta_type=type_id();
            user->base_meta.copy_func=copy_tag; user->base_meta.release_func=release_tag;
            nvds_add_user_meta_to_obj(object,user);
            const auto& box=object->rect_params;
            if(index)run->out<<",";
            run->out<<"{\"index\":"<<index<<",\"confidence\":"<<object->confidence<<",\"bbox\":["
                    <<box.left<<","<<box.top<<","<<box.left+box.width<<","<<box.top+box.height<<"]}";
        }
        run->out<<"]}\n";
    }
    return GST_PAD_PROBE_OK;
}
static GstPadProbeReturn after(GstPad*,GstPadProbeInfo* info,gpointer data) {
    auto* run=static_cast<Run*>(data);
    std::lock_guard<std::mutex> guard(run->mutex);
    auto* batch=gst_buffer_get_nvds_batch_meta(GST_PAD_PROBE_INFO_BUFFER(info));
    if(!batch) {run->failed=true;return GST_PAD_PROBE_DROP;}
    for(auto* f=batch->frame_meta_list;f;f=f->next) {
        auto* frame=static_cast<NvDsFrameMeta*>(f->data);
        auto key=std::make_tuple(frame->source_id,frame->frame_num,frame->buf_pts);
        InputFrame live{};
        if(run->input && !run->input->lookup(frame->buf_pts,live)) {
            std::cerr<<"LIVE_PTS_MAPPING_MISSING pts="<<frame->buf_pts<<std::endl;
            run->failed=true;g_main_loop_quit(run->loop);return GST_PAD_PROBE_DROP;
        }
        auto arrival=run->arrivals.find(key);
        if(arrival==run->arrivals.end()){run->failed=true;return GST_PAD_PROBE_DROP;}
        auto residence=std::chrono::duration<double,std::milli>(Clock::now()-arrival->second).count();
        run->arrivals.erase(arrival);
        run->out<<"{\"type\":\"native_output\",\"stream\":"<<frame->source_id<<",\"frame\":"<<frame->frame_num
                <<",\"pts_ns\":"<<frame->buf_pts<<",\"tracker_residence_ms\":"<<residence<<",\"native_records\":[";
        std::ostringstream snapshot; snapshot<<"{\"type\":\"sdk_frame\",\"source_epoch\":"<<run->epoch<<",\"source_id\":"<<frame->source_id<<",\"frame_sequence\":"<<frame->frame_num<<",\"media_pts_ns\":"<<frame->buf_pts<<",\"original_capture_time_ns\":null,\"width\":"<<frame->source_frame_width<<",\"height\":"<<frame->source_frame_height<<",\"records\":["; bool snapshot_comma=false;
        bool comma=false;
        for(auto* p=frame->obj_meta_list;p;p=p->next) {
            auto* object=static_cast<NvDsObjectMeta*>(p->data);
            if(!tracked_id(object->object_id)) continue;
            Provenance* found=nullptr;
            for(auto* u=object->obj_user_meta_list;u;u=u->next) {
                auto* meta=static_cast<NvDsUserMeta*>(u->data);
                if(meta->base_meta.meta_type!=type_id()) continue;
                auto* tag=static_cast<Provenance*>(meta->user_meta_data);
                if(tag && tag->source==frame->source_id && tag->frame==frame->frame_num && tag->pts==frame->buf_pts) found=tag;
            }
            bool pointer=false, bbox=false;
            if(found) {
                auto snapshot=run->evidence[key].find(found->index);
                if(snapshot!=run->evidence[key].end()) {
                    pointer=snapshot->second.object==object;
                    const auto& a=snapshot->second.box;
                    const auto& b=object->detector_bbox_info.org_bbox_coords;
                    bbox=std::isfinite(b.left)&&std::isfinite(b.top)&&std::isfinite(b.width)&&std::isfinite(b.height)
                         &&std::abs(a.left-b.left)<1e-4 &&std::abs(a.top-b.top)<1e-4
                         &&std::abs(a.width-b.width)<1e-4 &&std::abs(a.height-b.height)<1e-4;
                }
            }
            bool associated=found && pointer && bbox;
            const auto& current=object->detector_bbox_info.org_bbox_coords;
            if(associated && frame->source_frame_width==run->mux_width && frame->source_frame_height==run->mux_height && valid_geometry(current.left,current.top,current.width,current.height,frame->source_frame_width,frame->source_frame_height,object->confidence)) {
                std::ostringstream message; message<<"{\"type\":\"sdk_current_record\",\"source_id\":"<<frame->source_id<<",\"frame_sequence\":"<<frame->frame_num<<",\"media_pts_ns\":"<<frame->buf_pts<<",\"original_capture_time_ns\":"<<(run->input && live.capture_ns ? std::to_string(live.capture_ns) : "null")<<",\"capture_provenance\":\""<<(run->input ? "live-source-reported-or-unknown" : "offline-media-pts-only")<<"\",\"track_id\":"<<object->object_id<<",\"width\":"<<frame->source_frame_width<<",\"height\":"<<frame->source_frame_height<<",\"confidence\":"<<object->confidence<<",\"detector_bbox_ltwh\":["<<current.left<<","<<current.top<<","<<current.width<<","<<current.height<<"]}";
                if(snapshot_comma)snapshot<<","; snapshot_comma=true; snapshot<<message.str();
            }
            if(comma) run->out<<","; comma=true;
            run->out<<"{\"track_id\":"<<object->object_id<<",\"detector_associated\":"<<(associated?"true":"false")
                    <<",\"current_tag\":"<<(found?"true":"false")<<",\"same_pre_object\":"<<(pointer?"true":"false")
                    <<",\"detector_bbox_matches\":"<<(bbox?"true":"false")
                    <<",\"detection_index\":";
            if(associated) run->out<<found->index; else run->out<<"null";
            run->out<<"}";
        }
        snapshot<<"],\"input_provenance\":"; InputFrame input_frame{};
        if(run->input && run->input->lookup(frame->buf_pts,input_frame)) {
            snapshot<<"{\"source_epoch\":"<<input_frame.epoch<<",\"input_sequence\":"<<input_frame.sequence<<",\"camera_frame_id\":"; if(input_frame.camera_id==~0ULL)snapshot<<"null";else snapshot<<input_frame.camera_id;
            snapshot<<",\"reported_capture_ns\":";if(input_frame.capture_ns)snapshot<<input_frame.capture_ns;else snapshot<<"null";
            snapshot<<",\"camera_receive_monotonic_ns\":"<<input_frame.receive_ns<<"}";
        }else snapshot<<"null";
        snapshot<<",\"decode_ingress_monotonic_ns\":";
        auto decoded_at=run->decoded_ns.find(frame->buf_pts);
        if(decoded_at!=run->decoded_ns.end()){snapshot<<decoded_at->second;run->decoded_ns.erase(decoded_at);}else snapshot<<"null";
        if(run->input) snapshot<<",\"input_sequence\":"<<live.sequence<<",\"camera_frame_id\":"<<(live.camera_id==G_MAXUINT64 ? "null" : std::to_string(live.camera_id))<<",\"reported_capture_ns\":"<<live.capture_ns<<",\"host_receive_monotonic_ns\":"<<live.receive_ns<<",\"capture_provenance\":\"live-source-reported-or-unknown\"";
        snapshot<<",\"infer_ingress_monotonic_ns\":"<<run->ingress_ns.at(key)<<",\"publish_monotonic_ns\":"<<monotonic_ns()<<"}"; run->push.offer(snapshot.str());
        run->ingress_ns.erase(key);
        run->out<<"]}\n"; ++run->frames; if(run->frames>=300){g_main_loop_quit(run->loop);}
        run->evidence.erase(key);
        if(!run->out) run->failed=true;
    }
    return GST_PAD_PROBE_OK;
}
static gboolean bus(GstBus*,GstMessage* msg,gpointer data) {
    auto* r=static_cast<Run*>(data);
    if(GST_MESSAGE_TYPE(msg)==GST_MESSAGE_ERROR) {
        GError* e=nullptr;gchar* debug=nullptr;gst_message_parse_error(msg,&e,&debug);
        std::cerr<<(e?e->message:"unknown error")<<"\n";g_clear_error(&e);g_free(debug);
        r->failed=true;g_main_loop_quit(r->loop);
    } else if(GST_MESSAGE_TYPE(msg)==GST_MESSAGE_EOS) {r->eos=true;g_main_loop_quit(r->loop);}
    return G_SOURCE_CONTINUE;
}
static gboolean timeout(gpointer data) {
    auto* r=static_cast<Run*>(data);r->failed=true;r->timedout=true;g_main_loop_quit(r->loop);return G_SOURCE_REMOVE;
}
int main(int argc,char** argv) {
    if(argc!=4 && argc!=5) {std::cerr<<"usage: native_tracker_runner launch_string output.jsonl timeout_s [normal|empty|stale]\n";return 2;}
    guint seconds=0;try {seconds=std::stoul(argv[3]);}catch(...) {return 2;} if(!seconds)return 2;
    gst_init(&argc,&argv);Run r; try{r.epoch=std::stoull(std::getenv("PFV2_EPOCH")?std::getenv("PFV2_EPOCH"):"0");}catch(...){return 2;} if(!r.epoch)return 2;r.loop=g_main_loop_new(nullptr,FALSE);r.out.open(argv[2]);if(!r.out)return 2;
    if(argc==5)r.mode=argv[4];
    if(r.mode!="normal" && r.mode!="empty" && r.mode!="stale")return 2;
    GError* error=nullptr;auto* pipeline=gst_parse_launch(argv[1],&error);
    if(error || !pipeline) {if(error)std::cerr<<error->message;g_clear_error(&error);return 3;}
    auto* mux=gst_bin_get_by_name(GST_BIN(pipeline),"mux"); if(!mux)return 3; g_object_get(mux,"width",&r.mux_width,"height",&r.mux_height,nullptr); gst_object_unref(mux);
    auto* infer=gst_bin_get_by_name(GST_BIN(pipeline),"pgie");
    auto* decode=gst_bin_get_by_name(GST_BIN(pipeline),"decode"); if(!decode)return 3;
    auto* appsrc=gst_bin_get_by_name(GST_BIN(pipeline),"input"); std::unique_ptr<AppInput> feeder;
    if(appsrc){const char* descriptor=std::getenv("PFV2_FRAME_FD");if(!descriptor)return 3;feeder=std::make_unique<AppInput>(appsrc,std::atoi(descriptor),r.epoch);r.input=feeder.get();}
    if(!appsrc)g_signal_connect(decode,"pad-added",G_CALLBACK(decoded_pad),&r);
    else {auto* decoded_src=gst_element_get_static_pad(decode,"src");gst_pad_add_probe(decoded_src,GST_PAD_PROBE_TYPE_BUFFER,decoded,&r,nullptr);gst_object_unref(decoded_src);}
    auto* tracker=gst_bin_get_by_name(GST_BIN(pipeline),"tracker");
    if(!infer || !tracker)return 3;
    auto* pre=gst_element_get_static_pad(infer,"src");auto* post=gst_element_get_static_pad(tracker,"src");
    auto* infer_in=gst_element_get_static_pad(infer,"sink");
    gst_pad_add_probe(infer_in,GST_PAD_PROBE_TYPE_BUFFER,ingress,&r,nullptr);
    auto* tracker_in=gst_element_get_static_pad(tracker,"sink");
    gst_pad_add_probe(tracker_in,GST_PAD_PROBE_TYPE_EVENT_DOWNSTREAM,events,&r,nullptr);
    gst_pad_add_probe(post,GST_PAD_PROBE_TYPE_EVENT_DOWNSTREAM,events,&r,nullptr);
    gst_pad_add_probe(pre,GST_PAD_PROBE_TYPE_BUFFER,before,&r,nullptr);
    gst_pad_add_probe(post,GST_PAD_PROBE_TYPE_BUFFER,after,&r,nullptr);
    auto* b=gst_element_get_bus(pipeline);guint watch=gst_bus_add_watch(b,bus,&r);gst_object_unref(b);
    guint timer=g_timeout_add_seconds(seconds,timeout,&r);
    if(gst_element_set_state(pipeline,GST_STATE_PLAYING)==GST_STATE_CHANGE_FAILURE)r.failed=true;
    else {std::ofstream ready(std::string(argv[2])+".ready");ready<<monotonic_ns()<<"\n";ready.close();if(feeder)feeder->start();g_main_loop_run(r.loop);}
    if(g_main_context_find_source_by_id(nullptr,timer))g_source_remove(timer);
    g_source_remove(watch);auto teardown=gst_element_set_state(pipeline,GST_STATE_NULL);
    if(teardown==GST_STATE_CHANGE_FAILURE)r.failed=true;
    r.out<<"{\"type\":\"summary\",\"eos\":"<<(r.eos?"true":"false")
         <<",\"timeout\":"<<(r.timedout?"true":"false")<<",\"frames\":"<<r.frames
         <<",\"teardown_requested\":true,\"failed\":"<<(r.failed?"true":"false")<<"}\n";
    if(!r.out)r.failed=true;
    gst_object_unref(pre);gst_object_unref(post);gst_object_unref(tracker_in);gst_object_unref(infer);gst_object_unref(tracker);
    gst_object_unref(infer_in);
    feeder.reset(); if(appsrc)gst_object_unref(appsrc);
    gst_object_unref(decode);
    gst_object_unref(pipeline);g_main_loop_unref(r.loop);
    return r.failed || (!r.eos && r.frames<300) || !r.frames ? 1 : 0;
}
