package com.weightscale;

import java.util.ArrayList;
import java.util.LinkedList;
import java.util.List;
import java.util.Queue;

/**
 * 信号处理器 - 实现多种信号处理算法
 * 包括基础算法、自适应滤波、卡尔曼滤波、机器学习辅助等
 */
public class SignalProcessor {
    
    /**
     * 算法类型枚举
     */
    public enum AlgorithmType {
        BASIC("基础算法"),
        ADAPTIVE_FILTER("自适应滤波"),
        KALMAN_FILTER("卡尔曼滤波"),
        MULTI_STAGE("多级滤波"),
        MACHINE_LEARNING("机器学习辅助")
        ;
        
        private final String displayName;
        
        AlgorithmType(String displayName) {
            this.displayName = displayName;
        }
        
        public String getDisplayName() {
            return displayName;
        }
    }
    
    // 当前选择的算法类型
    private AlgorithmType currentAlgorithm = AlgorithmType.MULTI_STAGE;
    
    // 滤波器参数（优化后）
    private static final float IIR_ALPHA_BASE = 0.3f; // IIR低通滤波器基础系数
    private static final int FIR_WINDOW_SIZE = 3; // FIR移动平均窗口大小（减小）
    private static final int MEDIAN_WINDOW_SIZE = 5; // 中值滤波窗口大小（减小）
    private static final float OUTLIER_THRESHOLD = 3.0f; // 异常值检测阈值（标准差倍数）
    
    // 卡尔曼滤波器参数（优化后 - 自适应）
    private float kalmanGain = 0.1f;
    private float estimatedValue = 0f;
    private float errorCovariance = 1f;
    private float processNoise = 0.01f; // 动态调整
    private float measurementNoise = 0.1f; // 动态调整
    
    // 数据缓冲区
    private Queue<Float> iirBuffer = new LinkedList<>();
    private Queue<Float> firBuffer = new LinkedList<>();
    private Queue<Float> medianBuffer = new LinkedList<>();
    private Queue<Float> rawBuffer = new LinkedList<>();
    
    // 信号质量评估
    private float signalQuality = 1.0f;
    private static final int QUALITY_WINDOW_SIZE = 20;
    
    // 自适应参数
    private float adaptiveThreshold = 0.5f;
    private static final float ADAPTIVE_LEARNING_RATE = 0.05f;
    
    // 陀螺仪相关参数（优化后）
    private Queue<Float> gyroXBuffer = new LinkedList<>();
    private Queue<Float> gyroYBuffer = new LinkedList<>();
    private Queue<Float> gyroZBuffer = new LinkedList<>();
    private static final int GYRO_BUFFER_SIZE = 15; // 增加缓冲区大小
    private float gyroMotionThreshold = 0.3f; // 陀螺仪运动检测阈值（自适应）
    private boolean isDeviceStable = true;
    private float motionConfidence = 1.0f; // 运动置信度
    
    // 传感器融合参数
    private float fusionWeight = 0.7f; // 加速度计权重
    private static final float FUSION_LEARNING_RATE = 0.02f;
    
    public SignalProcessor() {
        this(AlgorithmType.MULTI_STAGE); // 默认使用多级滤波
    }
    
    public SignalProcessor(AlgorithmType algorithmType) {
        this.currentAlgorithm = algorithmType;
        
        // 初始化缓冲区
        for (int i = 0; i < FIR_WINDOW_SIZE; i++) {
            firBuffer.add(0f);
        }
        for (int i = 0; i < MEDIAN_WINDOW_SIZE; i++) {
            medianBuffer.add(0f);
        }
        for (int i = 0; i < QUALITY_WINDOW_SIZE; i++) {
            rawBuffer.add(0f);
        }
        for (int i = 0; i < GYRO_BUFFER_SIZE; i++) {
            gyroXBuffer.add(0f);
            gyroYBuffer.add(0f);
            gyroZBuffer.add(0f);
        }
        
        // 初始化自适应参数
        updateKalmanParameters();
        updateGyroMotionThreshold();
    }
    
    /**
     * 处理传感器数据并返回优化后的重量值
     * @param sensorDelta 传感器数据变化量
     * @param tareWeight 皮重
     * @return 处理后的重量值
     */
    public float processSensorData(float sensorDelta, float tareWeight) {
        // 1. 原始数据预处理
        float rawWeight = Math.abs(sensorDelta) * 1000; // 转换为克
        
        // 2. 基于陀螺仪数据的运动检测
        detectMotionFromGyroscope();
        
        // 3. 运动补偿处理
        rawWeight = applyMotionCompensation(rawWeight);
        
        // 4. 异常值检测和处理
        rawWeight = detectAndHandleOutliers(rawWeight);
        
        // 5. 根据选择的算法类型进行处理
        float processedWeight = applyAlgorithmProcessing(rawWeight);
        
        // 6. 传感器融合
        float fusedWeight = applySensorFusion(processedWeight);
        
        // 7. 信号质量评估
        updateSignalQuality(rawWeight);
        
        // 8. 自适应阈值调整
        updateAdaptiveThreshold();
        
        // 9. 减去皮重并确保非负
        float finalWeight = Math.max(0, fusedWeight - tareWeight);
        
        return finalWeight;
    }
    
    /**
     * 异常值检测和处理
     */
    private float detectAndHandleOutliers(float value) {
        // 添加到原始数据缓冲区
        rawBuffer.add(value);
        if (rawBuffer.size() > QUALITY_WINDOW_SIZE) {
            rawBuffer.remove();
        }
        
        if (rawBuffer.size() < QUALITY_WINDOW_SIZE) {
            return value; // 数据不足，直接返回
        }
        
        // 计算统计量
        float mean = calculateMean(rawBuffer);
        float stdDev = calculateStandardDeviation(rawBuffer, mean);
        
        // 检测异常值
        if (stdDev > 0) {
            float zScore = Math.abs(value - mean) / stdDev;
            if (zScore > OUTLIER_THRESHOLD) {
                // 异常值，使用中位数替代
                return calculateMedian(rawBuffer);
            }
        }
        
        return value;
    }
    
    /**
     * 多级滤波处理
     */
    private float applyMultiStageFiltering(float value) {
        // 第一级：IIR低通滤波
        float iirFiltered = applyIIRLowPassFilter(value);
        
        // 第二级：FIR移动平均滤波
        float firFiltered = applyFIRMovingAverage(iirFiltered);
        
        // 第三级：中值滤波
        float medianFiltered = applyMedianFilter(firFiltered);
        
        return medianFiltered;
    }
    
    /**
     * IIR低通滤波器（优化后 - 自适应系数）
     */
    private float applyIIRLowPassFilter(float value) {
        if (iirBuffer.isEmpty()) {
            iirBuffer.add(value);
            return value;
        }
        
        // 基于信号质量自适应调整IIR系数
        float adaptiveIIRAlpha = calculateAdaptiveIIRAlpha();
        float lastValue = iirBuffer.peek();
        float filteredValue = adaptiveIIRAlpha * value + (1 - adaptiveIIRAlpha) * lastValue;
        
        iirBuffer.add(filteredValue);
        if (iirBuffer.size() > 1) {
            iirBuffer.remove();
        }
        
        return filteredValue;
    }
    
    /**
     * 计算自适应IIR系数
     */
    private float calculateAdaptiveIIRAlpha() {
        // 信号质量好时响应更快，质量差时更平滑
        return Math.max(0.1f, Math.min(0.5f, IIR_ALPHA_BASE * signalQuality));
    }
    
    /**
     * FIR移动平均滤波器
     */
    private float applyFIRMovingAverage(float value) {
        firBuffer.add(value);
        if (firBuffer.size() > FIR_WINDOW_SIZE) {
            firBuffer.remove();
        }
        
        return calculateMean(firBuffer);
    }
    
    /**
     * 中值滤波器
     */
    private float applyMedianFilter(float value) {
        medianBuffer.add(value);
        if (medianBuffer.size() > MEDIAN_WINDOW_SIZE) {
            medianBuffer.remove();
        }
        
        return calculateMedian(medianBuffer);
    }
    
    /**
     * 卡尔曼滤波器（优化后 - 自适应参数）
     */
    private float applyKalmanFilter(float measurement) {
        // 更新卡尔曼滤波参数
        updateKalmanParameters();
        
        // 预测步骤
        float predictedValue = estimatedValue;
        float predictedErrorCovariance = errorCovariance + processNoise;
        
        // 更新步骤
        kalmanGain = predictedErrorCovariance / (predictedErrorCovariance + measurementNoise);
        estimatedValue = predictedValue + kalmanGain * (measurement - predictedValue);
        errorCovariance = (1 - kalmanGain) * predictedErrorCovariance;
        
        return estimatedValue;
    }
    
    /**
     * 更新卡尔曼滤波参数
     */
    private void updateKalmanParameters() {
        // 信号质量差时增加测量噪声，质量好时减少
        measurementNoise = 0.05f + 0.15f * (1 - signalQuality);
        processNoise = 0.005f + 0.015f * (1 - signalQuality);
    }
    
    /**
     * 更新信号质量评估
     */
    private void updateSignalQuality(float currentValue) {
        if (rawBuffer.size() < QUALITY_WINDOW_SIZE) {
            return;
        }
        
        float mean = calculateMean(rawBuffer);
        float variance = calculateVariance(rawBuffer, mean);
        
        // 信号质量基于方差计算，方差越小质量越高
        float quality = 1.0f / (1.0f + variance * 10);
        
        // 平滑更新信号质量
        signalQuality = 0.9f * signalQuality + 0.1f * quality;
        signalQuality = Math.max(0.1f, Math.min(1.0f, signalQuality));
    }
    
    /**
     * 更新自适应阈值
     */
    private void updateAdaptiveThreshold() {
        if (rawBuffer.size() < QUALITY_WINDOW_SIZE) {
            return;
        }
        
        float mean = calculateMean(rawBuffer);
        float stdDev = calculateStandardDeviation(rawBuffer, mean);
        
        // 根据信号质量和噪声水平调整阈值
        float targetThreshold = stdDev * 2 * (2 - signalQuality);
        
        // 平滑更新阈值
        adaptiveThreshold = (1 - ADAPTIVE_LEARNING_RATE) * adaptiveThreshold + 
                           ADAPTIVE_LEARNING_RATE * targetThreshold;
        
        adaptiveThreshold = Math.max(0.1f, Math.min(2.0f, adaptiveThreshold));
    }
    
    /**
     * 计算平均值
     */
    private float calculateMean(Iterable<Float> data) {
        float sum = 0;
        int count = 0;
        for (float value : data) {
            sum += value;
            count++;
        }
        return count > 0 ? sum / count : 0;
    }
    
    /**
     * 计算中位数
     */
    private float calculateMedian(Iterable<Float> data) {
        List<Float> sortedList = new ArrayList<>();
        for (float value : data) {
            sortedList.add(value);
        }
        sortedList.sort(Float::compare);
        
        int size = sortedList.size();
        if (size == 0) return 0;
        if (size % 2 == 1) {
            return sortedList.get(size / 2);
        } else {
            return (sortedList.get(size / 2 - 1) + sortedList.get(size / 2)) / 2;
        }
    }
    
    /**
     * 计算方差
     */
    private float calculateVariance(Iterable<Float> data, float mean) {
        float sum = 0;
        int count = 0;
        for (float value : data) {
            sum += Math.pow(value - mean, 2);
            count++;
        }
        return count > 0 ? sum / count : 0;
    }
    
    /**
     * 计算标准差
     */
    private float calculateStandardDeviation(Iterable<Float> data, float mean) {
        return (float) Math.sqrt(calculateVariance(data, mean));
    }
    
    /**
     * 获取当前信号质量
     */
    public float getSignalQuality() {
        return signalQuality;
    }
    
    /**
     * 获取当前自适应阈值
     */
    public float getAdaptiveThreshold() {
        return adaptiveThreshold;
    }
    
    /**
     * 更新陀螺仪数据
     * @param gyroX X轴角速度
     * @param gyroY Y轴角速度
     * @param gyroZ Z轴角速度
     */
    public void updateGyroscopeData(float gyroX, float gyroY, float gyroZ) {
        // 添加到陀螺仪缓冲区
        gyroXBuffer.add(gyroX);
        gyroYBuffer.add(gyroY);
        gyroZBuffer.add(gyroZ);
        
        // 保持缓冲区大小
        if (gyroXBuffer.size() > GYRO_BUFFER_SIZE) {
            gyroXBuffer.remove();
        }
        if (gyroYBuffer.size() > GYRO_BUFFER_SIZE) {
            gyroYBuffer.remove();
        }
        if (gyroZBuffer.size() > GYRO_BUFFER_SIZE) {
            gyroZBuffer.remove();
        }
    }
    
    /**
     * 基于陀螺仪数据检测设备运动（优化后 - 自适应阈值）
     */
    private void detectMotionFromGyroscope() {
        if (gyroXBuffer.size() < GYRO_BUFFER_SIZE || 
            gyroYBuffer.size() < GYRO_BUFFER_SIZE || 
            gyroZBuffer.size() < GYRO_BUFFER_SIZE) {
            return;
        }
        
        // 更新自适应运动阈值
        updateGyroMotionThreshold();
        
        // 计算各轴的平均角速度
        float avgGyroX = calculateMean(gyroXBuffer);
        float avgGyroY = calculateMean(gyroYBuffer);
        float avgGyroZ = calculateMean(gyroZBuffer);
        
        // 计算总角速度
        float totalGyro = (float) Math.sqrt(avgGyroX * avgGyroX + 
                                         avgGyroY * avgGyroY + 
                                         avgGyroZ * avgGyroZ);
        
        // 多维度运动检测
        boolean xMotion = Math.abs(avgGyroX) > gyroMotionThreshold * 0.8f;
        boolean yMotion = Math.abs(avgGyroY) > gyroMotionThreshold * 0.8f;
        boolean zMotion = Math.abs(avgGyroZ) > gyroMotionThreshold * 0.8f;
        
        // 检测运动状态（综合判断）
        boolean wasStable = isDeviceStable;
        isDeviceStable = totalGyro < gyroMotionThreshold && !(xMotion && yMotion && zMotion);
        
        // 更新运动置信度（更平滑的调整）
        float confidenceDelta = isDeviceStable ? 0.05f : -0.08f;
        motionConfidence = Math.max(0.1f, Math.min(1.0f, motionConfidence + confidenceDelta));
    }
    
    /**
     * 更新陀螺仪运动阈值
     */
    private void updateGyroMotionThreshold() {
        // 基于历史数据动态调整阈值
        float historicalGyroLevel = calculateHistoricalGyroLevel();
        float targetThreshold = Math.max(0.2f, Math.min(1.0f, historicalGyroLevel * 1.5f));
        
        // 平滑更新阈值
        float learningRate = 0.02f;
        gyroMotionThreshold = (1 - learningRate) * gyroMotionThreshold + learningRate * targetThreshold;
    }
    
    /**
     * 计算历史陀螺仪水平
     */
    private float calculateHistoricalGyroLevel() {
        if (gyroXBuffer.isEmpty() || gyroYBuffer.isEmpty() || gyroZBuffer.isEmpty()) {
            return 0.3f;
        }
        
        // 计算最近数据的平均角速度
        float avgGyroX = calculateMean(gyroXBuffer);
        float avgGyroY = calculateMean(gyroYBuffer);
        float avgGyroZ = calculateMean(gyroZBuffer);
        
        return (float) Math.sqrt(avgGyroX * avgGyroX + avgGyroY * avgGyroY + avgGyroZ * avgGyroZ);
    }
    
    /**
     * 应用运动补偿
     */
    private float applyMotionCompensation(float weight) {
        if (!isDeviceStable) {
            // 设备运动时，降低数据可信度
            float compensationFactor = motionConfidence;
            return weight * compensationFactor;
        }
        return weight;
    }
    
    /**
     * 传感器融合（优化后 - 改进的融合逻辑）
     */
    private float applySensorFusion(float accelerometerWeight) {
        // 基于运动置信度动态调整融合权重
        float targetFusionWeight = isDeviceStable ? 0.85f : 0.6f;
        fusionWeight = (1 - FUSION_LEARNING_RATE) * fusionWeight + 
                      FUSION_LEARNING_RATE * targetFusionWeight;
        
        // 计算运动补偿因子
        float motionCompensationFactor = calculateMotionCompensationFactor();
        
        // 改进的传感器融合
        float fusedWeight = accelerometerWeight * fusionWeight + 
                          accelerometerWeight * motionCompensationFactor * (1 - fusionWeight);
        
        return fusedWeight;
    }
    
    /**
     * 计算运动补偿因子（优化后）
     */
    private float calculateMotionCompensationFactor() {
        if (gyroXBuffer.isEmpty() || gyroYBuffer.isEmpty() || gyroZBuffer.isEmpty()) {
            return 1.0f;
        }
        
        // 基于陀螺仪数据计算运动影响
        float gyroX = calculateMean(gyroXBuffer);
        float gyroY = calculateMean(gyroYBuffer);
        float gyroZ = calculateMean(gyroZBuffer);
        
        // 计算总角速度
        float totalGyro = (float) Math.sqrt(gyroX * gyroX + gyroY * gyroY + gyroZ * gyroZ);
        
        // 基于运动状态计算补偿因子
        if (isDeviceStable) {
            // 稳定状态下，轻微补偿
            return Math.max(0.95f, 1.0f - totalGyro * 0.1f);
        } else {
            // 运动状态下，根据运动置信度调整补偿
            float baseCompensation = motionConfidence * 0.8f;
            float motionPenalty = Math.min(0.5f, totalGyro * 0.3f);
            return Math.max(0.3f, baseCompensation - motionPenalty);
        }
    }
    
    /**
     * 获取设备稳定性状态
     */
    public boolean isDeviceStable() {
        return isDeviceStable;
    }
    
    /**
     * 获取运动置信度
     */
    public float getMotionConfidence() {
        return motionConfidence;
    }
    
    /**
     * 根据当前选择的算法类型处理数据
     * @param rawWeight 原始重量数据
     * @return 处理后的重量数据
     */
    private float applyAlgorithmProcessing(float rawWeight) {
        switch (currentAlgorithm) {
            case BASIC:
                return applyBasicAlgorithm(rawWeight);
            case ADAPTIVE_FILTER:
                return applyAdaptiveFilterAlgorithm(rawWeight);
            case KALMAN_FILTER:
                return applyKalmanFilterAlgorithm(rawWeight);
            case MULTI_STAGE:
                return applyMultiStageAlgorithm(rawWeight);
            case MACHINE_LEARNING:
                return applyMachineLearningAlgorithm(rawWeight);
            default:
                return applyMultiStageAlgorithm(rawWeight);
        }
    }
    
    /**
     * 基础算法 - 简单的移动平均滤波
     */
    private float applyBasicAlgorithm(float rawWeight) {
        // 简单的移动平均滤波
        return applyFIRMovingAverage(rawWeight);
    }
    
    /**
     * 自适应滤波算法 - 基于信号质量调整滤波强度
     */
    private float applyAdaptiveFilterAlgorithm(float rawWeight) {
        // 自适应IIR滤波
        float iirFiltered = applyIIRLowPassFilter(rawWeight);
        
        // 自适应FIR滤波（基于信号质量调整窗口大小）
        int adaptiveWindowSize = Math.max(3, Math.min(7, (int)(5 * signalQuality)));
        float firFiltered = applyAdaptiveFIRFilter(iirFiltered, adaptiveWindowSize);
        
        return firFiltered;
    }
    
    /**
     * 自适应FIR滤波器
     */
    private float applyAdaptiveFIRFilter(float value, int windowSize) {
        Queue<Float> adaptiveBuffer = new LinkedList<>();
        
        // 使用当前firBuffer的数据，但调整窗口大小
        List<Float> tempList = new ArrayList<>(firBuffer);
        int startIndex = Math.max(0, tempList.size() - windowSize);
        
        for (int i = startIndex; i < tempList.size(); i++) {
            adaptiveBuffer.add(tempList.get(i));
        }
        
        adaptiveBuffer.add(value);
        if (adaptiveBuffer.size() > windowSize) {
            adaptiveBuffer.remove();
        }
        
        return calculateMean(adaptiveBuffer);
    }
    
    /**
     * 卡尔曼滤波算法 - 专注于卡尔曼滤波
     */
    private float applyKalmanFilterAlgorithm(float rawWeight) {
        // 直接应用卡尔曼滤波
        return applyKalmanFilter(rawWeight);
    }
    
    /**
     * 多级滤波算法 - 完整的多级滤波处理
     */
    private float applyMultiStageAlgorithm(float rawWeight) {
        // 多级滤波处理
        float filteredWeight = applyMultiStageFiltering(rawWeight);
        
        // 卡尔曼滤波
        float kalmanFiltered = applyKalmanFilter(filteredWeight);
        
        return kalmanFiltered;
    }
    
    /**
     * 机器学习辅助算法 - 模拟机器学习效果
     */
    private float applyMachineLearningAlgorithm(float rawWeight) {
        // 多级滤波预处理
        float filteredWeight = applyMultiStageFiltering(rawWeight);
        
        // 卡尔曼滤波
        float kalmanFiltered = applyKalmanFilter(filteredWeight);
        
        // 模拟机器学习的非线性处理
        float mlProcessed = applyMachineLearningNonlinearProcessing(kalmanFiltered);
        
        return mlProcessed;
    }
    
    /**
     * 模拟机器学习的非线性处理
     */
    private float applyMachineLearningNonlinearProcessing(float value) {
        // 基于信号质量和运动置信度的非线性调整
        float qualityFactor = signalQuality * motionConfidence;
        
        // 非线性变换（模拟神经网络激活函数）
    float normalized = (float) Math.tanh(value / 1000); // 归一化
    float enhanced = normalized * (1 + qualityFactor * 0.5f); // 基于质量增强
    
    // 反归一化 - 使用对数函数替代atanh，因为Math.atanh在API 24+才支持
    return (float) (Math.log((1 + enhanced) / (1 - enhanced)) / 2 * 1000);
    }
    
    /**
     * 设置当前算法类型
     * @param algorithmType 算法类型
     */
    public void setAlgorithmType(AlgorithmType algorithmType) {
        this.currentAlgorithm = algorithmType;
        reset(); // 切换算法时重置状态
    }
    
    /**
     * 获取当前算法类型
     * @return 当前算法类型
     */
    public AlgorithmType getCurrentAlgorithm() {
        return currentAlgorithm;
    }
    
    /**
     * 获取算法描述
     * @return 算法描述
     */
    public String getAlgorithmDescription() {
        switch (currentAlgorithm) {
            case BASIC:
                return "基础算法：使用简单的移动平均滤波，响应速度快但精度较低";
            case ADAPTIVE_FILTER:
                return "自适应滤波：根据信号质量动态调整滤波参数，平衡响应速度和精度";
            case KALMAN_FILTER:
                return "卡尔曼滤波：使用卡尔曼滤波器进行最优估计，适合静态测量";
            case MULTI_STAGE:
                return "多级滤波：结合多种滤波技术，提供最佳的精度和稳定性";
            case MACHINE_LEARNING:
                return "机器学习辅助：模拟机器学习算法，提供非线性处理能力";
            default:
                return "未知算法";
        }
    }
    
    /**
     * 重置滤波器状态（优化后）
     */
    public void reset() {
        estimatedValue = 0f;
        errorCovariance = 1f;
        kalmanGain = 0.1f;
        signalQuality = 1.0f;
        adaptiveThreshold = 0.5f;
        isDeviceStable = true;
        motionConfidence = 1.0f;
        fusionWeight = 0.7f;
        
        // 重置自适应参数
        processNoise = 0.01f;
        measurementNoise = 0.1f;
        gyroMotionThreshold = 0.3f;
        
        iirBuffer.clear();
        firBuffer.clear();
        medianBuffer.clear();
        rawBuffer.clear();
        gyroXBuffer.clear();
        gyroYBuffer.clear();
        gyroZBuffer.clear();
        
        // 重新初始化缓冲区
        for (int i = 0; i < FIR_WINDOW_SIZE; i++) {
            firBuffer.add(0f);
        }
        for (int i = 0; i < MEDIAN_WINDOW_SIZE; i++) {
            medianBuffer.add(0f);
        }
        for (int i = 0; i < QUALITY_WINDOW_SIZE; i++) {
            rawBuffer.add(0f);
        }
        for (int i = 0; i < GYRO_BUFFER_SIZE; i++) {
            gyroXBuffer.add(0f);
            gyroYBuffer.add(0f);
            gyroZBuffer.add(0f);
        }
        
        // 重新初始化自适应参数
        updateKalmanParameters();
        updateGyroMotionThreshold();
    }
}