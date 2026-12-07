import 'package:flutter/material.dart';
import 'package:flutter/services.dart';

import 'state/robot_controller.dart';
import 'ui/home_screen.dart';

Future<void> main() async {
  WidgetsFlutterBinding.ensureInitialized();
  await SystemChrome.setPreferredOrientations([
    DeviceOrientation.landscapeLeft,
    DeviceOrientation.landscapeRight,
  ]);
  runApp(const MaxRobotApp());
}

class MaxRobotApp extends StatefulWidget {
  const MaxRobotApp({super.key});

  @override
  State<MaxRobotApp> createState() => _MaxRobotAppState();
}

class _MaxRobotAppState extends State<MaxRobotApp> {
  late final RobotController _controller;

  @override
  void initState() {
    super.initState();
    _controller = RobotController();
  }

  @override
  void dispose() {
    _controller.dispose();
    super.dispose();
  }

  @override
  Widget build(BuildContext context) {
    return MaterialApp(
      title: 'Max_robot_root',
      debugShowCheckedModeBanner: false,
      theme: ThemeData(
        useMaterial3: true,
        brightness: Brightness.dark,
        colorSchemeSeed: const Color(0xFF00D4FF),
        visualDensity: VisualDensity.compact,
      ),
      home: HomeScreen(controller: _controller),
    );
  }
}
