//
//  VideoLayerView.swift
//  MavicMiniAI
//
//  Render de video de baja latencia con AVSampleBufferDisplayLayer (acepta BGRA y NV12).
//  No usa @Published para los frames: evita re-renders de SwiftUI a 30 FPS.
//

import SwiftUI
import AVFoundation
import CoreMedia

public final class VideoFrameRenderer {
    public let layer: AVSampleBufferDisplayLayer = {
        let l = AVSampleBufferDisplayLayer()
        l.videoGravity = .resizeAspect
        l.backgroundColor = UIColor.black.cgColor
        return l
    }()

    public init() {}

    public func enqueue(_ pixelBuffer: CVPixelBuffer) {
        var formatDesc: CMVideoFormatDescription?
        guard CMVideoFormatDescriptionCreateForImageBuffer(
            allocator: kCFAllocatorDefault, imageBuffer: pixelBuffer, formatDescriptionOut: &formatDesc
        ) == noErr, let fd = formatDesc else { return }

        var timing = CMSampleTimingInfo(
            duration: .invalid,
            presentationTimeStamp: CMClockGetTime(CMClockGetHostTimeClock()),
            decodeTimeStamp: .invalid
        )
        var sample: CMSampleBuffer?
        guard CMSampleBufferCreateReadyWithImageBuffer(
            allocator: kCFAllocatorDefault,
            imageBuffer: pixelBuffer,
            formatDescription: fd,
            sampleTiming: &timing,
            sampleBufferOut: &sample
        ) == noErr, let sb = sample else { return }

        if let attachments = CMSampleBufferGetSampleAttachmentsArray(sb, createIfNecessary: true),
           CFArrayGetCount(attachments) > 0 {
            let dict = unsafeBitCast(CFArrayGetValueAtIndex(attachments, 0), to: CFMutableDictionary.self)
            CFDictionarySetValue(
                dict,
                Unmanaged.passUnretained(kCMSampleAttachmentKey_DisplayImmediately).toOpaque(),
                Unmanaged.passUnretained(kCFBooleanTrue).toOpaque()
            )
        }

        if layer.status == .failed { layer.flush() }
        layer.enqueue(sb)
    }
}

public struct VideoLayerView: UIViewRepresentable {
    let renderer: VideoFrameRenderer

    public func makeUIView(context: Context) -> LayerHostView {
        let view = LayerHostView()
        view.backgroundColor = .black
        view.layer.addSublayer(renderer.layer)
        view.hostedLayer = renderer.layer
        return view
    }

    public func updateUIView(_ uiView: LayerHostView, context: Context) {}

    public final class LayerHostView: UIView {
        var hostedLayer: CALayer?
        public override func layoutSubviews() {
            super.layoutSubviews()
            CATransaction.begin()
            CATransaction.setDisableActions(true)
            hostedLayer?.frame = bounds
            CATransaction.commit()
        }
    }
}
