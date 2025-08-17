package com.weightscale;

import android.content.Context;
import android.hardware.Sensor;
import android.hardware.SensorEvent;
import android.hardware.SensorEventListener;
import android.hardware.SensorManager;
import android.os.Bundle;
import android.os.Vibrator;
import android.view.View;
import android.widget.AdapterView;
import android.widget.ArrayAdapter;
import android.widget.Button;
import android.widget.Spinner;
import android.widget.TextView;
import android.widget.Toast;
import androidx.appcompat.app.AppCompatActivity;
import java.util.ArrayList;
import java.util.List;
import java.util.Locale;
import java.util.Queue;
import java.util.LinkedList;

public class MainActivity extends AppCompatActivity implements SensorEventListener {
    
    private SensorManager sensorManager;
    private Sensor accelerometer;
    private Sensor gyroscope;
    private TextView weightDisplay;
    private TextView statusText;
    private TextView algorithmDescription;
    private Button calibrateButton;
    private Button tareButton;
    private Spinner algorithmSpinner;
    private Vibrator vibrator;
    
    // 校准相关变量
    private float[] baselineValues = new float[3];
    private boolean isCalibrated = false;
    private boolean isCalibrating = false;
    private float tareWeight = 0f;
    
    // 传感器数据缓冲区
    private List<Float> sensorBuffer = new ArrayList<>();
    private static final int BUFFER_SIZE = 50;
    private static final float CALIBRATION_THRESHOLD = 0.1f;
    
    // 数据平滑处理
    private List<Float> weightBuffer = new ArrayList<>();
    private static final int WEIGHT_BUFFER_SIZE = 10;
    private static final float STABILITY_THRESHOLD = 0.5f; // 稳定性阈值
    
    // 信号处理器
    private SignalProcessor signalProcessor;
    
    @Override
    protected void onCreate(Bundle savedInstanceState) {
        super.onCreate(savedInstanceState);
        setContentView(R.layout.activity_main);
        
        // 初始化UI组件
        weightDisplay = findViewById(R.id.weight_display);
        statusText = findViewById(R.id.status_text);
        algorithmDescription = findViewById(R.id.algorithm_description);
        calibrateButton = findViewById(R.id.calibrate_button);
        tareButton = findViewById(R.id.tare_button);
        algorithmSpinner = findViewById(R.id.algorithm_spinner);
        
        // 初始化传感器
        sensorManager = (SensorManager) getSystemService(Context.SENSOR_SERVICE);
        if (sensorManager != null) {
            accelerometer = sensorManager.getDefaultSensor(Sensor.TYPE_ACCELEROMETER);
            gyroscope = sensorManager.getDefaultSensor(Sensor.TYPE_GYROSCOPE);
        }
        
        // 初始化振动器
        vibrator = (Vibrator) getSystemService(Context.VIBRATOR_SERVICE);
        
        // 初始化信号处理器
        signalProcessor = new SignalProcessor();
        
        // 初始化算法选择器
        setupAlgorithmSelector();
        
        // 设置按钮点击事件
        calibrateButton.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                startCalibration();
            }
        });
        
        tareButton.setOnClickListener(new View.OnClickListener() {
            @Override
            public void onClick(View v) {
                tareWeight();
            }
        });
        
        // 设置算法选择器监听器
        algorithmSpinner.setOnItemSelectedListener(new AdapterView.OnItemSelectedListener() {
            @Override
            public void onItemSelected(AdapterView<?> parent, View view, int position, long id) {
                onAlgorithmSelected(position);
            }
            
            @Override
            public void onNothingSelected(AdapterView<?> parent) {
                // 不做处理
            }
        });
    }
    
    @Override
    protected void onResume() {
        super.onResume();
        if (accelerometer != null) {
            sensorManager.registerListener(this, accelerometer, SensorManager.SENSOR_DELAY_NORMAL);
        }
        if (gyroscope != null) {
            sensorManager.registerListener(this, gyroscope, SensorManager.SENSOR_DELAY_NORMAL);
        }
    }
    
    @Override
    protected void onPause() {
        super.onPause();
        sensorManager.unregisterListener(this);
    }
    
    @Override
    public void onSensorChanged(SensorEvent event) {
        if (event.sensor.getType() == Sensor.TYPE_ACCELEROMETER) {
            float x = event.values[0];
            float y = event.values[1];
            float z = event.values[2];
            
            // 计算总加速度
            float totalAcceleration = (float) Math.sqrt(x * x + y * y + z * z);
            
            if (isCalibrating) {
                // 校准模式下收集数据
                sensorBuffer.add(totalAcceleration);
                if (sensorBuffer.size() >= BUFFER_SIZE) {
                    completeCalibration();
                }
            } else if (isCalibrated) {
                // 计算重量
                calculateWeight(totalAcceleration);
            }
        } else if (event.sensor.getType() == Sensor.TYPE_GYROSCOPE) {
            // 处理陀螺仪数据
            float gyroX = event.values[0];
            float gyroY = event.values[1];
            float gyroZ = event.values[2];
            
            // 将陀螺仪数据传递给信号处理器
            signalProcessor.updateGyroscopeData(gyroX, gyroY, gyroZ);
        }
    }
    
    @Override
    public void onAccuracyChanged(Sensor sensor, int accuracy) {
        // 传感器精度变化时的处理
    }
    
    private void startCalibration() {
        isCalibrating = true;
        isCalibrated = false;
        sensorBuffer.clear();
        
        // 重置信号处理器状态
        signalProcessor.reset();
        
        calibrateButton.setEnabled(false);
        statusText.setText(R.string.calibrating);
        
        // 提供振动反馈
        if (vibrator != null) {
            vibrator.vibrate(100);
        }
    }
    
    private void completeCalibration() {
        // 计算基准值
        float sum = 0;
        for (Float value : sensorBuffer) {
            sum += value;
        }
        float average = sum / sensorBuffer.size();
        
        // 检查数据稳定性
        boolean isStable = true;
        for (Float value : sensorBuffer) {
            if (Math.abs(value - average) > CALIBRATION_THRESHOLD) {
                isStable = false;
                break;
            }
        }
        
        if (isStable) {
            baselineValues[0] = average;
            baselineValues[1] = average;
            baselineValues[2] = average;
            isCalibrated = true;
            isCalibrating = false;
            
            calibrateButton.setEnabled(true);
            statusText.setText(R.string.calibrated);
            weightDisplay.setText("0.0 g");
            tareWeight = 0f;
            
            // 校准完成振动反馈
            if (vibrator != null) {
                vibrator.vibrate(200);
            }
        } else {
            // 校准失败，重新开始
            isCalibrating = false;
            sensorBuffer.clear();
            calibrateButton.setEnabled(true);
            statusText.setText("校准失败，请确保手机稳定");
            
            // 错误振动反馈
            if (vibrator != null) {
                vibrator.vibrate(500);
            }
        }
    }
    
    private void calculateWeight(float currentAcceleration) {
        if (!isCalibrated) return;
        
        // 计算相对于基准值的变化
        float baseline = baselineValues[2]; // 主要使用Z轴数据
        float delta = currentAcceleration - baseline;
        
        // 使用信号处理器进行优化的重量计算
        float processedWeight = signalProcessor.processSensorData(delta, tareWeight);
        
        // 添加到重量缓冲区进行平滑处理
        weightBuffer.add(processedWeight);
        if (weightBuffer.size() > WEIGHT_BUFFER_SIZE) {
            weightBuffer.remove(0);
        }
        
        // 计算平滑后的重量值
        float smoothedWeight = calculateSmoothedWeight();
        
        // 检查数据稳定性
        boolean isWeightStable = isWeightStable();
        
        // 只有在数据稳定时才更新显示
        if (isWeightStable || weightBuffer.size() < WEIGHT_BUFFER_SIZE) {
            weightDisplay.setText(String.format("%.1f g", smoothedWeight));
        }
        
        // 检测是否有物品放置
        boolean hasObject = smoothedWeight > 5; // 超过5克认为有物品
        float signalQuality = signalProcessor.getSignalQuality();
        String qualityText = signalQuality > 0.8 ? getString(R.string.signal_excellent) : 
                           signalQuality > 0.6 ? getString(R.string.signal_good) : 
                           signalQuality > 0.4 ? getString(R.string.signal_fair) : getString(R.string.signal_poor);
        
        // 获取设备稳定性和运动置信度
        boolean isDeviceStable = signalProcessor.isDeviceStable();
        float motionConfidence = signalProcessor.getMotionConfidence();
        
        if (hasObject) {
            // 有物品放置时显示放置状态、信号质量和设备稳定性
            String stabilityText = isDeviceStable ? getString(R.string.device_stable) : getString(R.string.device_moving);
            statusText.setText(getString(R.string.place_item) + " (" + qualityText + ", " + stabilityText + ")");
        } else {
            // 无物品时显示信号质量、设备稳定性和运动置信度
            String stabilityText = isDeviceStable ? getString(R.string.device_stable) : getString(R.string.device_moving);
            String confidenceText = String.format(getString(R.string.motion_confidence), motionConfidence * 100);
            statusText.setText(qualityText + " | " + stabilityText + " (" + confidenceText + ")");
        }
    }
    
    private void tareWeight() {
        if (isCalibrated) {
            // 获取当前显示的重量作为皮重
            String currentText = weightDisplay.getText().toString();
            try {
                String weightStr = currentText.replace(" g", "");
                float currentWeight = Float.parseFloat(weightStr);
                tareWeight = currentWeight;
                weightDisplay.setText("0.0 g");
                
                // 去皮成功振动反馈
                if (vibrator != null) {
                    vibrator.vibrate(150);
                }
            } catch (NumberFormatException e) {
                statusText.setText("去皮失败");
            }
        } else {
            statusText.setText("请先校准");
        }
    }
    
    /**
     * 计算平滑后的重量值
     */
    private float calculateSmoothedWeight() {
        if (weightBuffer.isEmpty()) return 0;
        
        // 使用移动平均算法进行平滑处理
        float sum = 0;
        for (Float weight : weightBuffer) {
            sum += weight;
        }
        return sum / weightBuffer.size();
    }
    
    /**
     * 检查重量数据是否稳定
     */
    private boolean isWeightStable() {
        if (weightBuffer.size() < WEIGHT_BUFFER_SIZE) return true;
        
        float average = calculateSmoothedWeight();
        float maxDeviation = 0;
        
        // 计算最大偏差
        for (Float weight : weightBuffer) {
            float deviation = Math.abs(weight - average);
            if (deviation > maxDeviation) {
                maxDeviation = deviation;
            }
        }
        
        // 如果最大偏差小于阈值，认为数据稳定
        return maxDeviation < STABILITY_THRESHOLD;
    }
    
    /**
     * 设置算法选择器
     */
    private void setupAlgorithmSelector() {
        // 获取算法类型数组
        SignalProcessor.AlgorithmType[] algorithms = SignalProcessor.AlgorithmType.values();
        String[] algorithmNames = new String[algorithms.length];
        
        for (int i = 0; i < algorithms.length; i++) {
            algorithmNames[i] = algorithms[i].getDisplayName();
        }
        
        // 创建适配器
        ArrayAdapter<String> adapter = new ArrayAdapter<>(
            this,
            android.R.layout.simple_spinner_item,
            algorithmNames
        );
        adapter.setDropDownViewResource(android.R.layout.simple_spinner_dropdown_item);
        
        // 设置适配器
        algorithmSpinner.setAdapter(adapter);
        
        // 设置当前选中的算法
        SignalProcessor.AlgorithmType currentAlgorithm = signalProcessor.getCurrentAlgorithm();
        for (int i = 0; i < algorithms.length; i++) {
            if (algorithms[i] == currentAlgorithm) {
                algorithmSpinner.setSelection(i);
                break;
            }
        }
        
        // 更新算法描述
        updateAlgorithmDescription();
    }
    
    /**
     * 算法选择事件处理
     * @param position 选中位置
     */
    private void onAlgorithmSelected(int position) {
        SignalProcessor.AlgorithmType[] algorithms = SignalProcessor.AlgorithmType.values();
        
        if (position >= 0 && position < algorithms.length) {
            SignalProcessor.AlgorithmType selectedAlgorithm = algorithms[position];
            
            // 如果算法没有改变，不执行操作
            if (selectedAlgorithm == signalProcessor.getCurrentAlgorithm()) {
                return;
            }
            
            // 设置新的算法类型
            signalProcessor.setAlgorithmType(selectedAlgorithm);
            
            // 更新算法描述
            updateAlgorithmDescription();
            
            // 显示切换提示
            String message = "已切换到：" + selectedAlgorithm.getDisplayName();
            Toast.makeText(this, message, Toast.LENGTH_SHORT).show();
            
            // 提供振动反馈
            if (vibrator != null) {
                vibrator.vibrate(100);
            }
            
            // 重置重量显示
            if (isCalibrated) {
                weightDisplay.setText("0.0 g");
                tareWeight = 0f;
                statusText.setText("算法已切换，请重新校准以获得最佳效果");
            }
        }
    }
    
    /**
     * 更新算法描述显示
     */
    private void updateAlgorithmDescription() {
        String description = signalProcessor.getAlgorithmDescription();
        algorithmDescription.setText(description);
    }
}