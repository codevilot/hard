for sig in (signal.SIGTERM, signal.SIGINT):
    signal.signal(sig, lambda *_: shutdown.set())
rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
node = Simulator(json.loads(sys.argv[3]))
executor = MultiThreadedExecutor(num_threads=3)
executor.add_node(node)
try:
    while not shutdown.is_set():
        executor.spin_once(timeout_sec=0.05)
except (KeyboardInterrupt, ExternalShutdownException):
    pass
finally:
    executor.shutdown()
    node.destroy_node()
    rclpy.try_shutdown()
